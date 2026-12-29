// Package foam runs OpenFOAM on closed triangle meshes: builds the grid, runs the solver on all cores and reads back drag and pressure.
package foam

import (
	"bufio"
	"fmt"
	"math"
	"os"
)

type V = [3]float64
type Part struct {
	Name string    `json:"name"`
	Tri  [][3]V    `json:"-"`
	Flat []float32 `json:"tri"` // 9 numbers per triangle, mm, from the page
}

func sub(a, b V) V       { return V{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func dot(a, b V) float64 { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
func cross(a, b V) V {
	return V{a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}
func (p *Part) Unpack() {
	if p.Tri == nil {
		for i := 0; i+8 < len(p.Flat); i += 9 {
			var t [3]V
			for k := 0; k < 9; k++ {
				t[k/3][k%3] = float64(p.Flat[i+k])
			}
			p.Tri = append(p.Tri, t)
		}
	}
}
func (p *Part) measure() (area, vol float64, lo, hi V) {
	lo, hi = V{1e9, 1e9, 1e9}, V{-1e9, -1e9, -1e9}
	for _, t := range p.Tri {
		n := cross(sub(t[1], t[0]), sub(t[2], t[0]))
		area += math.Sqrt(dot(n, n)) / 2
		vol += dot(t[0], cross(t[1], t[2])) / 6
		for _, v := range t {
			for k := 0; k < 3; k++ {
				lo[k], hi[k] = math.Min(lo[k], v[k]), math.Max(hi[k], v[k])
			}
		}
	}
	return
}

// open edges: a closed mesh uses every edge twice, once in each direction
func (p *Part) openEdges() int {
	type e [6]int32
	m := map[e]int{}
	q := func(v V) [3]int32 {
		return [3]int32{int32(math.Round(v[0] * 1e3)), int32(math.Round(v[1] * 1e3)), int32(math.Round(v[2] * 1e3))}
	}
	for _, t := range p.Tri {
		for k := 0; k < 3; k++ {
			a, b := q(t[k]), q(t[(k+1)%3])
			if a != b {
				m[e{a[0], a[1], a[2], b[0], b[1], b[2]}]++
				m[e{b[0], b[1], b[2], a[0], a[1], a[2]}]--
			}
		}
	}
	n := 0
	for _, c := range m {
		if c > 0 {
			n += c
		}
	}
	return n
}

// mirrored says whether the whole shape is its own mirror image across the plane axis = 0.
func mirrored(parts []Part, axis int) bool {
	type k [3]int32
	m := map[k]bool{}
	key := func(v V, s float64) k {
		v[axis] *= s
		return k{int32(math.Round(v[0] * 50)), int32(math.Round(v[1] * 50)), int32(math.Round(v[2] * 50))}
	}
	for _, p := range parts {
		for _, t := range p.Tri {
			for _, v := range t {
				m[key(v, 1)] = true
			}
		}
	}
	miss := 0
	for _, p := range parts {
		for _, t := range p.Tri {
			for _, v := range t {
				q := key(v, -1)
				ok := false
				for a := int32(-1); a <= 1 && !ok; a++ {
					for b := int32(-1); b <= 1 && !ok; b++ {
						for c := int32(-1); c <= 1 && !ok; c++ {
							ok = m[k{q[0] + a, q[1] + b, q[2] + c}]
						}
					}
				}
				if !ok {
					miss++
				}
			}
		}
	}
	return miss == 0
}
func (p *Part) writeSTL(f, name string) error {
	h, e := os.Create(f)
	if e != nil {
		return e
	}
	w := bufio.NewWriter(h)
	fmt.Fprintf(w, "solid %s\n", name)
	for _, t := range p.Tri {
		n := cross(sub(t[1], t[0]), sub(t[2], t[0]))
		l := math.Sqrt(dot(n, n))
		if l == 0 {
			continue
		}
		fmt.Fprintf(w, "facet normal %g %g %g\nouter loop\n", n[0]/l, n[1]/l, n[2]/l)
		for _, v := range t {
			fmt.Fprintf(w, "vertex %.8g %.8g %.8g\n", v[0]*1e-3, v[1]*1e-3, v[2]*1e-3)
		}
		w.WriteString("endloop\nendfacet\n")
	}
	fmt.Fprintf(w, "endsolid %s\n", name)
	if e = w.Flush(); e != nil {
		return e
	}
	return h.Close()
}
