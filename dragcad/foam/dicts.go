package foam

import (
	"fmt"
	"math"
	"os"
	"path/filepath"
	"strings"
)

const Nu, Rho = 1.516e-5, 1.204 // air at 20 C

type Config struct {
	Speed float64 `json:"speed"` // m/s
	Alpha float64 `json:"alpha"` // degrees, nose up
	Fine  int     `json:"fine"`  // 0 quick, 1 normal, 2 fine
	Cores int     `json:"cores"`
	Dir   string  `json:"-"`
	Keep  bool    `json:"-"`
}
type skin struct {
	low bool    // cells reach down to the skin, no wall formula
	y1  float64 // first cell, m
	n   int     // layers
}

type plan struct {
	symY, symZ bool
	mult       float64
	s, h       float64 // m, surface cell and background cell
	lev        int
	extra      []int
	skin       []skin
	lo, hi     V
	size       float64
	its        int
	np         [3]int
	names      []string
	span       V
	want       float64 // skin faces
}

func file(dir, f, body string, class ...string) error {
	c := "dictionary"
	if len(class) > 0 {
		c = class[0]
	}
	p := filepath.Join(dir, filepath.FromSlash(f))
	if e := os.MkdirAll(filepath.Dir(p), 0755); e != nil {
		return e
	}
	return os.WriteFile(p, []byte(fmt.Sprintf("FoamFile { version 2.0; format ascii; class %s; object %s; }\n%s\n", c, filepath.Base(p), body)), 0644)
}

func newPlan(parts []Part, c Config) *plan {
	p := &plan{mult: 1, lo: V{1e9, 1e9, 1e9}, hi: V{-1e9, -1e9, -1e9}}
	A := 0.
	var ar, vo, ln []float64
	for i := range parts {
		a, v, lo, hi := parts[i].measure()
		A += a * 1e-6
		ar, vo, ln = append(ar, a*1e-6), append(vo, v*1e-9), append(ln, (hi[0]-lo[0])*1e-3)
		for k := 0; k < 3; k++ {
			p.lo[k], p.hi[k] = math.Min(p.lo[k], lo[k]*1e-3), math.Max(p.hi[k], hi[k]*1e-3)
		}
		p.names = append(p.names, fmt.Sprintf("part%d", i))
	}
	p.symY = mirrored(parts, 1)
	p.symZ = c.Alpha == 0 && mirrored(parts, 2)
	if p.symY {
		p.mult *= 2
	}
	if p.symZ {
		p.mult *= 2
	}
	p.size = math.Max(p.hi[0]-p.lo[0], math.Max(p.hi[1]-p.lo[1], p.hi[2]-p.lo[2]))
	n := []float64{7e3, 2.2e4, 6e4}[c.Fine] // faces wanted on the skin
	p.want = n
	p.its = []int{250, 400, 600}[c.Fine]
	p.s = math.Sqrt(A / p.mult / n)
	p.lev = int(math.Max(3, math.Ceil(math.Log2(p.size/3.5/p.s))))
	p.h = p.s * math.Pow(2, float64(p.lev))
	for i := range parts { // thin parts get smaller cells: about 8 across the thickness
		t := 2.6 * vo[i] / ar[i]
		e := 0
		for e < 2 && p.s/math.Pow(2, float64(e)) > t/7 {
			e++
		}
		p.extra = append(p.extra, e)
	}
	for i := range parts { // cells next to the skin, for the speed and length of each part
		L := math.Max(ln[i], 1e-3)
		Re := math.Max(c.Speed*L/Nu, 1e4)
		ut := c.Speed * math.Sqrt(.0592*math.Pow(Re*.5, -.2)/2)
		w := skin{y1: 70 * Nu / ut, n: 1}
		if .37*L*math.Pow(Re, -.2) < 8*w.y1 { // the slow layer is too thin for a wall formula: follow it down to the skin
			w.low = true
			w.y1 = 4 * Nu / ut
			for t := w.y1; t*1.25 < .6*p.s/math.Pow(2, float64(p.extra[i])) && w.n < 7; w.n++ {
				t *= 1.3
			}
		} else {
			w.y1 = math.Min(w.y1, .3*p.s)
			for t := w.y1; t*1.25 < .6*p.s && w.n < 6; w.n++ {
				t *= 1.3
			}
		}
		w.n = max(w.n, 2)
		p.skin = append(p.skin, w)
	}
	p.np = split(c.Cores)
	return p
}
func split(n int) [3]int {
	b := [3]int{n, 1, 1}
	for x := 1; x <= n; x++ {
		for y := 1; x*y <= n; y++ {
			if z := n / (x * y); x*y*z == n && z <= y && y <= x && x-z < b[0]-b[2] {
				b = [3]int{x, y, z}
			}
		}
	}
	return b
}

func (p *plan) mesh(parts []Part, c Config) error {
	d := c.Dir
	for i := range parts {
		if e := os.MkdirAll(filepath.Join(d, "constant", "triSurface"), 0755); e != nil {
			return e
		}
		if e := parts[i].writeSTL(filepath.Join(d, "constant", "triSurface", p.names[i]+".stl"), p.names[i]); e != nil {
			return e
		}
	}
	mid := (p.lo[0] + p.hi[0]) / 2
	round := func(v float64) float64 { return math.Ceil(v/p.h) * p.h }
	a, b := V{mid - round(3.2*p.size), 0, 0}, V{mid + round(5*p.size), 0, 0}
	f := make([]string, 2)
	for k := 1; k < 3; k++ {
		s := k == 1 && p.symY || k == 2 && p.symZ
		b[k] = round(math.Max(p.hi[k], 0) + 2.7*p.size)
		if s {
			f[k-1] = fmt.Sprintf("sym%d { type symmetryPlane; faces (%s); }", k, []string{"(0 1 5 4)", "(0 3 2 1)"}[k-1])
		} else {
			a[k] = -round(math.Max(-p.lo[k], 0) + 2.7*p.size)
			f[k-1] = fmt.Sprintf("far%d { type patch; faces (%s); }", k, []string{"(0 1 5 4)", "(0 3 2 1)"}[k-1])
		}
		p.span[k] = b[k] - a[k]
	}
	p.span[0] = b[0] - a[0]
	n := func(k int) int { return int(math.Round((b[k] - a[k]) / p.h)) }
	v := ""
	for _, q := range [][3]int{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}} {
		for k := 0; k < 3; k++ {
			v += []string{"(", "", ""}[k] + fmt.Sprintf("%.9g", []float64{a[k], b[k]}[q[k]]) + []string{" ", " ", ") "}[k]
		}
	}
	if e := file(d, "system/blockMeshDict", fmt.Sprintf("scale 1; vertices (%s); blocks (hex (0 1 2 3 4 5 6 7) (%d %d %d) simpleGrading (1 1 1)); edges (); boundary (far { type patch; faces ((0 4 7 3) (1 2 6 5) (3 7 6 2) (4 5 6 7)); } %s %s); mergePatchPairs ();", v, n(0), n(1), n(2), f[0], f[1])); e != nil {
		return e
	}
	g, rs, rr, ly := "", "", "", ""
	for i, k := range p.names {
		l, s := p.lev+p.extra[i], p.s/math.Pow(2, float64(p.extra[i]))
		g += fmt.Sprintf("%s.stl { type triSurfaceMesh; name %s; } ", k, k)
		rs += fmt.Sprintf("%s { level (%d %d); patchInfo { type wall; } } ", k, l, l)
		rr += k + " { mode distance; levels ("
		far := 0.
		for q, m := l, 0; q >= 1; q, m = q-1, m+1 { // every level, so that a small shape is found from the coarsest cells
			d := 1.2 * p.h / math.Pow(2, float64(q-1))
			if m < 3 {
				d = math.Max(d, []float64{4, 14, 40}[m]*s)
			}
			far = math.Max(d, far*1.05)
			rr += fmt.Sprintf("(%.6g %d) ", far, q)
		}
		rr += "); } "
		for e, T := range parts[i].noses(1e3*p.s/math.Pow(2, float64(p.extra[i])), p.want*p.mult) { // rounded noses need finer cells than flat skin
			if len(T) == 0 {
				continue
			}
			n, c := fmt.Sprintf("nose%d_%d", i, e+1), s/math.Pow(2, float64(e+1))
			q := Part{Tri: T}
			if e := q.writeSTL(filepath.Join(d, "constant", "triSurface", n+".stl"), n); e != nil {
				return e
			}
			g += fmt.Sprintf("%s.stl { type triSurfaceMesh; name %s; } ", n, n)
			rr += fmt.Sprintf("%s { mode distance; levels ((%.6g %d)); } ", n, 5*c, l+e+1)
		}
		ly += fmt.Sprintf("%s { nSurfaceLayers %d; firstLayerThickness %.6g; expansionRatio 1.3; minThickness %.6g; } ", k, p.skin[i].n, p.skin[i].y1, p.skin[i].y1/3)
	}
	w := .12 * p.size
	loc := V{a[0] + .3123*p.h, b[1] - .3711*p.h, b[2] - .4127*p.h}
	return file(d, "system/snappyHexMeshDict", fmt.Sprintf(`castellatedMesh true; snap true; addLayers true;
geometry { %s wake { type box; min (%.6g %.6g %.6g); max (%.6g %.6g %.6g); } }
castellatedMeshControls { maxLocalCells 20000000; maxGlobalCells 20000000; minRefinementCells 0; maxLoadUnbalance 0.1; nCellsBetweenLevels 3; features (); refinementSurfaces { %s } resolveFeatureAngle 35; refinementRegions { %s wake { mode inside; levels ((1 %d)); } } locationInMesh (%.6g %.6g %.6g); allowFreeStandingZoneFaces true; }
snapControls { nSmoothPatch 3; tolerance 2.0; nSolveIter 50; nRelaxIter 5; nFeatureSnapIter 8; implicitFeatureSnap true; explicitFeatureSnap false; }
addLayersControls { relativeSizes false; layers { %s } expansionRatio 1.3; firstLayerThickness %.6g; minThickness %.6g; nGrow 0; featureAngle 170; nRelaxIter 5; nSmoothSurfaceNormals 2; nSmoothNormals 3; nSmoothThickness 10; maxFaceThicknessRatio 0.6; maxThicknessToMedialRatio 0.5; minMedialAxisAngle 90; nBufferCellsNoExtrude 0; nLayerIter 40; nRelaxedIter 20; }
meshQualityControls { maxNonOrtho 65; maxBoundarySkewness 20; maxInternalSkewness 4; maxConcave 80; minVol 1e-18; minTetQuality 1e-15; minArea -1; minTwist 0.02; minDeterminant 0.001; minFaceWeight 0.05; minVolRatio 0.01; minTriangleTwist -1; nSmoothScale 4; errorReduction 0.75; relaxed { maxNonOrtho 75; } } mergeTolerance 1e-7; debug 0;`,
		g, mid, p.lo[1]-w, p.lo[2]-w, p.hi[0]+.6*p.size, p.hi[1]+w, p.hi[2]+w, rs, rr, max(p.lev-3, 1), loc[0], loc[1], loc[2], ly, p.skin[0].y1, p.skin[0].y1/3))
}

func (p *plan) numerics(c Config, its, every int, calm bool) error {
	d := c.Dir
	a := c.Alpha * math.Pi / 180
	walls := strings.Join(p.names, " ")
	fo := ""
	for _, n := range p.names {
		fo += fmt.Sprintf("f_%s { type forces; libs (forces); patches (%s); rho rhoInf; rhoInf %g; CofR (0 0 0); writeControl timeStep; writeInterval 1; log no; }\n", n, n, Rho)
	}
	fo += "shear { type wallShearStress; libs (fieldFunctionObjects); patches (" + walls + "); writeControl none; executeControl timeStep; executeInterval " + fmt.Sprint(every) + "; log no; }\n"
	fo += fmt.Sprintf("skin { type surfaces; libs (sampling); writeControl timeStep; writeInterval %d; surfaceFormat vtk; formatOptions { vtk { legacy true; format ascii; } } fields (p wallShearStress); surfaces { skin { type patch; patches (%s); interpolate false; } } }\n", every, walls)
	cz := (p.lo[2] + p.hi[2]) / 2
	cy := (p.lo[1] + p.hi[1]) / 2
	if p.symZ {
		cz = 1e-6
	}
	if p.symY {
		cy = 1e-6
	}
	fo += fmt.Sprintf("cut { type surfaces; libs (sampling); writeControl timeStep; writeInterval %d; surfaceFormat vtk; formatOptions { vtk { legacy true; format ascii; } } fields (U p); surfaces { side { type cuttingPlane; planeType pointAndNormal; pointAndNormalDict { point (0 %g 0); normal (0 1 0); } interpolate true; } top { type cuttingPlane; planeType pointAndNormal; pointAndNormalDict { point (0 0 %g); normal (0 0 1); } interpolate true; } } }\n", every, cy, cz)
	if calm {
		fo = ""
	}
	if e := file(d, "system/controlDict", fmt.Sprintf("application simpleFoam; startFrom latestTime; startTime 0; stopAt endTime; endTime %d; deltaT 1; writeControl timeStep; writeInterval %d; purgeWrite 1; writeFormat binary; writePrecision 9; runTimeModifiable no;\nfunctions {\n%s}", its, its, fo)); e != nil {
		return e
	}
	sch, rel := "linearUpwind grad(U)", "equations { U 0.8; k 0.6; omega 0.6; } fields { p 0.5; }"
	if calm { // first-order, damped start
		sch, rel = "upwind", "equations { U 0.6; k 0.4; omega 0.4; } fields { p 0.3; }"
	}
	if e := file(d, "system/fvSchemes", `ddtSchemes { default steadyState; } gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1; grad(k) cellLimited Gauss linear 1; grad(omega) cellLimited Gauss linear 1; }
divSchemes { default none; div(phi,U) bounded Gauss `+sch+`; div(phi,k) bounded Gauss limitedLinear 1; div(phi,omega) bounded Gauss limitedLinear 1; div((nuEff*dev2(T(grad(U))))) Gauss linear; }
laplacianSchemes { default Gauss linear limited 0.5; } interpolationSchemes { default linear; } snGradSchemes { default limited 0.5; } wallDist { method meshWave; }`); e != nil {
		return e
	}
	if e := file(d, "system/fvSolution", `solvers { p { solver GAMG; smoother DICGaussSeidel; tolerance 1e-9; relTol 0.05; } "(U|k|omega)" { solver PBiCGStab; preconditioner DILU; tolerance 1e-11; relTol 0.05; } }
SIMPLE { nNonOrthogonalCorrectors 0; consistent yes; } relaxationFactors { `+rel+` }`); e != nil {
		return e
	}
	if e := file(d, "system/decomposeParDict", fmt.Sprintf("numberOfSubdomains %d; method hierarchical; coeffs { n (%d %d %d); order xyz; }", p.np[0]*p.np[1]*p.np[2], p.np[0], p.np[1], p.np[2])); e != nil {
		return e
	}
	_ = a
	return nil
}

func (p *plan) fields(c Config, dirs []string) error {
	U, a := c.Speed, c.Alpha*math.Pi/180
	k := 1.5 * (.005 * U) * (.005 * U)
	om := k / (5 * Nu)
	vec := fmt.Sprintf("(%.9g 0 %.9g)", U*math.Cos(a), U*math.Sin(a))
	io := func(v float64) string {
		return fmt.Sprintf("type inletOutlet; inletValue uniform %g; value uniform %g;", v, v)
	}
	kw := "type kqRWallFunction; value uniform 0.1;"
	for i, w := range p.skin {
		if w.low {
			kw += " } " + p.names[i] + " { type kLowReWallFunction; value uniform 1e-6;"
		}
	}
	for _, d := range dirs {
		f := func(n, dim, val, wall, far, cls string) error {
			return file(d, "0/"+n, fmt.Sprintf("dimensions %s; internalField uniform %s; boundaryField { \"part.*\" { %s } \"far.*\" { %s } \"sym.*\" { type symmetryPlane; } \"proc.*\" { type processor; value uniform %s; } }", dim, val, wall, far, val), cls)
		}
		for _, e := range []error{
			f("U", "[0 1 -1 0 0 0 0]", vec, "type noSlip;", "type freestreamVelocity; freestreamValue uniform "+vec+";", "volVectorField"),
			f("p", "[0 2 -2 0 0 0 0]", "0", "type zeroGradient;", "type freestreamPressure; freestreamValue uniform 0;", "volScalarField"),
			f("k", "[0 2 -2 0 0 0 0]", fmt.Sprint(k), kw, io(k), "volScalarField"),
			f("omega", "[0 0 -1 0 0 0 0]", fmt.Sprint(om), fmt.Sprintf("type omegaWallFunction; value uniform %g;", om), io(om), "volScalarField"),
			f("nut", "[0 2 -1 0 0 0 0]", fmt.Sprint(5*Nu), "type nutUSpaldingWallFunction; value uniform 0;", "type calculated; value uniform 0;", "volScalarField"),
		} {
			if e != nil {
				return e
			}
		}
	}
	if e := file(c.Dir, "constant/transportProperties", fmt.Sprintf("transportModel Newtonian; nu %g;", Nu)); e != nil {
		return e
	}
	return file(c.Dir, "constant/turbulenceProperties", "simulationType RAS; RAS { RASModel kOmegaSST; turbulence on; printCoeffs off; }")
}
