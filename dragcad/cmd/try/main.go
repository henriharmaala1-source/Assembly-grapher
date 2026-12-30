// Known shapes through the whole chain.   go run ./cmd/try <case> <0|1|2> [speed]
package main

import (
	"dragcad/foam"
	"encoding/json"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strconv"
	"time"
)

type V = foam.V

func main() {
	n, U := os.Args[1], 30.
	var t [][3]V
	ref, lit := 1., ""
	bar := func(P [][2]float64, span float64) {
		t = foam.Extrude(P, span, V{0, span / 2, 0}, V{1, 0, 0}, V{0, 0, 1}, V{0, -1, 0})
	}
	rect := func(c, h float64) [][2]float64 {
		return [][2]float64{{0, -h / 2}, {c, -h / 2}, {c, h / 2}, {0, h / 2}}
	}
	switch n {
	case "cube":
		bar(rect(40, 40), 40)
		ref, lit = 1600, "Cd 1.05"
	case "bar1":
		bar(rect(20, 20), 200)
		ref, lit = 4000, "Cd about 1.4 (square bar, length 10 x side)"
	case "bar4":
		bar(rect(40, 10), 200)
		ref, lit = 2000, "Cd about 1.0"
	case "wing":
		bar(foam.Naca(.15, 60, 60), 240)
		U = 100
		ref, lit = 60*240, "Cd 0.0145 on chord area (XFOIL, tripped)"
	case "arm":
		bar(foam.Naca(.25, 32, 60), 200)
		ref, lit = 32*200, "Cd 0.0267 on chord area (XFOIL, tripped)"
	default:
		var o struct {
			X, R   []float64
			U, Cfd float64
		}
		b, e := os.ReadFile(n)
		if e != nil {
			panic(e)
		}
		json.Unmarshal(b, &o)
		var P [][2]float64
		for i := range o.X {
			P = append(P, [2]float64{o.X[i], o.R[i]})
		}
		P[0][1], P[len(P)-1][1] = 0, 0
		t = foam.Revolve(P, 72)
		U, lit = o.U, fmt.Sprintf("2D OpenFOAM %.1f mm2", o.Cfd)
	}
	f := 0
	if len(os.Args) > 2 {
		f, _ = strconv.Atoi(os.Args[2])
	}
	if len(os.Args) > 3 {
		U, _ = strconv.ParseFloat(os.Args[3], 64)
	}
	cores, _ := strconv.Atoi(os.Getenv("CORES"))
	dir := filepath.Join(os.Getenv("OUT"), filepath.Base(n)+"_"+strconv.Itoa(f))
	j, e := foam.Start([]foam.Part{{Name: n, Tri: t}}, foam.Config{Speed: U, Fine: f, Cores: cores, Dir: dir}, os.Getenv("PACK"))
	if e != nil {
		panic(e)
	}
	note := ""
	for run := true; run; {
		select {
		case <-j.Done:
			run = false
		case <-time.After(300 * time.Millisecond):
		}
		if s := j.Status(); s.Note != note {
			note = s.Note
			fmt.Printf("  %5.1f s  %s\n", s.Secs, note)
		}
	}
	s := j.Status()
	fmt.Printf("%s: %s %s cells %d, step %d, %.0f s, symmetry x%d | area %.1f mm2 (pressure %.1f friction %.1f) wander %.2f%% C %.4f | %s\n", filepath.Base(n), s.Stage, s.Err, s.Cells, s.Step, s.Secs, s.Sym, s.Total.Drag, s.Total.Press, s.Total.Fric, s.Wander*100, s.Total.Drag/ref, lit)
	_ = math.Pi
}
