package foam

import (
	"bufio"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"os"
	"path/filepath"
	"strconv"
)

// Surface is a triangle mesh with values per point, or per triangle for the skin.
type Surface struct {
	P    []float32 // xyz, mm
	Tri  []int32
	Cp   []float32
	Vec  []float32 // skin: friction / dynamic pressure, cut: air speed / flight speed (3 numbers each)
	Cell bool
}

func readVTK(f string) (P []float32, poly [][]int32, data map[string][]float32, cell bool, err error) {
	h, e := os.Open(f)
	if e != nil {
		return nil, nil, nil, false, e
	}
	defer h.Close()
	sc := bufio.NewScanner(h)
	sc.Buffer(make([]byte, 1<<16), 1<<24)
	sc.Split(bufio.ScanWords)
	data = map[string][]float32{}
	next := func() string {
		if sc.Scan() {
			return sc.Text()
		}
		return ""
	}
	num := func() int { n, _ := strconv.Atoi(next()); return n }
	floats := func(n int) []float32 {
		r := make([]float32, n)
		for i := range r {
			v, _ := strconv.ParseFloat(next(), 32)
			r[i] = float32(v)
		}
		return r
	}
	for w := next(); w != ""; w = next() {
		switch w {
		case "POINTS":
			n := num()
			next()
			P = floats(3 * n)
		case "POLYGONS":
			n := num()
			next()
			for i := 0; i < n; i++ {
				q := make([]int32, num())
				for k := range q {
					q[k] = int32(num())
				}
				poly = append(poly, q)
			}
		case "CELL_DATA", "POINT_DATA":
			cell = w == "CELL_DATA"
			next() // number of items
			next() // FIELD
			next()
			k := num()
			for i := 0; i < k; i++ {
				name := next()
				c := num()
				n := num()
				next()
				data[name] = floats(c * n)
			}
		}
	}
	if len(P) == 0 {
		return nil, nil, nil, false, errors.New("the result file is not complete yet")
	}
	return
}

// Result reads the newest skin or cut picture and mirrors it back to the whole shape.
func (j *Job) Result(kind string) (*Surface, error) {
	st := j.Status()
	if st.Picture == 0 {
		return nil, errors.New("no picture yet")
	}
	sub, f := "cut", kind+".vtk"
	if kind == "skin" {
		sub = "skin"
	} else if kind != "side" && kind != "top" {
		return nil, errors.New("unknown picture")
	}
	P, poly, D, cell, e := readVTK(filepath.Join(j.cfg.Dir, "postProcessing", sub, fmt.Sprint(st.Picture), f))
	if e != nil {
		return nil, e
	}
	U := float32(j.cfg.Speed)
	q := .5 * U * U
	s := &Surface{P: P, Cell: cell}
	for i := range s.P {
		s.P[i] *= 1000
	}
	V, k := D["U"], 1/U
	if kind == "skin" {
		V, k = D["wallShearStress"], -1/q // the solver stores the pull of the wall on the air
	}
	pr := D["p"]
	if cell {
		for i, g := range poly {
			for t := 2; t < len(g); t++ {
				s.Tri = append(s.Tri, g[0], g[t-1], g[t])
				s.Cp = append(s.Cp, pr[i]/q)
				s.Vec = append(s.Vec, V[3*i]*k, V[3*i+1]*k, V[3*i+2]*k)
			}
		}
	} else {
		for _, g := range poly {
			for t := 2; t < len(g); t++ {
				s.Tri = append(s.Tri, g[0], g[t-1], g[t])
			}
		}
		for i := range pr {
			s.Cp = append(s.Cp, pr[i]/q)
			s.Vec = append(s.Vec, V[3*i]*k, V[3*i+1]*k, V[3*i+2]*k)
		}
	}
	if j.plan.symY {
		s.mirror(1)
	}
	if j.plan.symZ {
		s.mirror(2)
	}
	return s, nil
}
func (s *Surface) mirror(ax int) {
	flat := true // a cut lying in the mirror plane is its own image
	for i := ax; i < len(s.P); i += 3 {
		if math.Abs(float64(s.P[i])) > .01 {
			flat = false
			break
		}
	}
	if flat {
		return
	}
	n, t, c := len(s.P), len(s.Tri), len(s.Cp)
	for i := 0; i < n; i++ {
		v := s.P[i]
		if i%3 == ax {
			v = -v
		}
		s.P = append(s.P, v)
	}
	for i := 0; i < t; i += 3 {
		o := int32(n / 3)
		s.Tri = append(s.Tri, s.Tri[i]+o, s.Tri[i+2]+o, s.Tri[i+1]+o)
	}
	s.Cp = append(s.Cp, s.Cp[:c]...)
	for i := 0; i < 3*c; i++ {
		v := s.Vec[i]
		if i%3 == ax {
			v = -v
		}
		s.Vec = append(s.Vec, v)
	}
}

// Write sends: points, triangles, values, per-triangle flag, then the arrays, little-endian.
func (s *Surface) Write(w io.Writer) error {
	c := int32(0)
	if s.Cell {
		c = 1
	}
	for _, v := range []any{[]int32{int32(len(s.P) / 3), int32(len(s.Tri) / 3), int32(len(s.Cp)), c}, s.P, s.Tri, s.Cp, s.Vec} {
		if e := binary.Write(w, binary.LittleEndian, v); e != nil {
			return e
		}
	}
	return nil
}
