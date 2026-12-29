package foam

import "math"

// noses returns the triangles on tightly rounded skin. First list: radius under 7 cells, wants cells of half the size.
// Second list: radius under 3.5 cells, wants a quarter. Sharp edges are left out. A list that would cost too many cells comes back empty.
func (p *Part) noses(s, faces float64) (out [2][][3]V) {
	type key [6]int32
	q := func(v V) (r [3]int32) {
		for k := range r {
			r[k] = int32(math.Round(v[k] * 1e3))
		}
		return
	}
	n, A := make([]V, len(p.Tri)), make([]float64, len(p.Tri))
	edge := map[key]int{}
	for i, t := range p.Tri {
		c := cross(sub(t[1], t[0]), sub(t[2], t[0]))
		l := math.Sqrt(dot(c, c))
		A[i] = l / 2
		if l > 0 {
			n[i] = V{c[0] / l, c[1] / l, c[2] / l}
		}
		for k := 0; k < 3; k++ {
			a, b := q(t[k]), q(t[(k+1)%3])
			edge[key{a[0], a[1], a[2], b[0], b[1], b[2]}] = i
		}
	}
	R := make([]float64, len(p.Tri))
	for i := range R {
		R[i] = 1e9
	}
	for i, t := range p.Tri {
		for k := 0; k < 3; k++ {
			a, b := q(t[k]), q(t[(k+1)%3])
			j, ok := edge[key{b[0], b[1], b[2], a[0], a[1], a[2]}]
			if !ok || A[i] == 0 || A[j] == 0 {
				continue
			}
			th := math.Acos(math.Max(-1, math.Min(1, dot(n[i], n[j]))))
			if e := sub(t[(k+1)%3], t[k]); th > .01 && th < .6 {
				r := (A[i] + A[j]) / math.Sqrt(dot(e, e)) / th
				R[i], R[j] = math.Min(R[i], r), math.Min(R[j], r)
			}
		}
	}
	for m, lim := range []float64{7, 3.5} {
		a := 0.
		for i, t := range p.Tri {
			if R[i] < lim*s {
				a += A[i]
				out[m] = append(out[m], t)
			}
		}
		if c := s / math.Pow(2, float64(m+1)); a/(c*c) > []float64{.6, .5}[m]*faces {
			out[m] = nil
		}
	}
	return
}
