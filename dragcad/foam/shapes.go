package foam

import "math"

// Extrude makes a closed prism from an outline (u, v, counter-clockwise) along w, placed by o + u*U + v*V + w*W.
func Extrude(P [][2]float64, len float64, o, U, W, N V) (t [][3]V) {
	at := func(p [2]float64, h float64) V {
		return V{o[0] + U[0]*p[0] + W[0]*p[1] + N[0]*h, o[1] + U[1]*p[0] + W[1]*p[1] + N[1]*h, o[2] + U[2]*p[0] + W[2]*p[1] + N[2]*h}
	}
	n := 0
	for range P {
		n++
	}
	var c [2]float64
	for _, p := range P {
		c[0] += p[0] / float64(n)
		c[1] += p[1] / float64(n)
	}
	for i := range P {
		a, b := P[i], P[(i+1)%n]
		t = append(t, [3]V{at(a, 0), at(b, 0), at(b, len)}, [3]V{at(a, 0), at(b, len), at(a, len)}, [3]V{at(c, 0), at(b, 0), at(a, 0)}, [3]V{at(c, len), at(a, len), at(b, len)})
	}
	return
}
func Revolve(P [][2]float64, seg int) (t [][3]V) { // outline x, r from nose to tail with r = 0 at both ends
	at := func(p [2]float64, k int) V {
		a := 2 * math.Pi * float64(k%seg) / float64(seg)
		return V{p[0], p[1] * math.Cos(a), p[1] * math.Sin(a)}
	}
	for i := 0; i+1 < len(P); i++ {
		for k := 0; k < seg; k++ {
			a, b, c, d := at(P[i], k), at(P[i+1], k), at(P[i+1], k+1), at(P[i], k+1)
			if P[i+1][1] > 0 {
				t = append(t, [3]V{a, c, b})
			}
			if P[i][1] > 0 {
				t = append(t, [3]V{a, d, c})
			}
		}
	}
	return
}
func Naca(th, c float64, n int) (P [][2]float64) { // symmetric 4-digit, leading edge at u = 0
	y := func(x float64) float64 {
		return 5 * th * c * (.2969*math.Sqrt(x) - .126*x - .3516*x*x + .2843*x*x*x - .1036*x*x*x*x)
	}
	for i := 0; i <= n; i++ {
		x := .5 * (1 + math.Cos(math.Pi*float64(i)/float64(n)))
		P = append(P, [2]float64{x * c, y(x)})
	}
	for i := 1; i < n; i++ {
		x := .5 * (1 - math.Cos(math.Pi*float64(i)/float64(n)))
		P = append(P, [2]float64{x * c, -y(x)})
	}
	return
}
