//go:build ignore

package main

import (
	"bufio"
	"encoding/binary"
	"flag"
	"fmt"
	"math"
	"os"
	"runtime"
	"sync"
	"text/template"

	"github.com/Opioid/rgbe"
	"github.com/hunterloftis/pbr/pkg/geom"
	// "github.com/hunterloftis/pbr/pkg/surface"
	// "github.com/hunterloftis/pbr/pkg/material"
)

type MeshType struct {
	NumVertices int
	NumFaces    int
}

var sin = math.Sin
var cos = math.Cos
var tan = math.Tan
var pow = math.Pow
var sqrt = math.Sqrt
var pi = math.Pi
var abs = math.Abs
var min = math.Min
var max = math.Max
var t = 0.0
var frameNumber = 0

func sign(x float64) float64 {
	if x < 0 {
		return -1
	} else {
		return 1
	}
}
func spow(x, y float64) float64 {
	return sign(x) * pow(abs(x), y)
}

func pushout(x, duty, degree float64) float64 {
	return spow(pow(x, duty)*2-1, degree)/2 + .5
}

func strength(n int, x float64) float64 {
	return pow(2, sin(pow(float64(n), .5)*(x+float64(n)/3)))
}

type SLR2 struct {
	AspectRatio float64
	Lens        float64
	FStop       float64
	Focus       float64
	FOV         float64

	trans    *geom.Mtx
	inv      *geom.Mtx
	position geom.Vec
	target   geom.Vec
}

var zAxis = geom.Dir{.707, .707, 0}

// NewSLR constructs a new camera with 35mm sensor full-frame / 50mm lens defaults.
func NewSLR2() *SLR2 {
	s := &SLR2{
		Lens:     0.050, // 50mm focal length
		FStop:    4,
		Focus:    1,
		position: geom.Vec{0, 0, 0},
		target:   geom.Vec{0, 0, -5},
	}
	fmt.Println("constructor")
	s.transform()
	return s
}

// LookAt orients a Camera to face a target.
func (s *SLR2) LookAt(target geom.Vec) *SLR2 {
	s.target = target
	fmt.Println("LookAt")
	s.transform()
	return s
}

// MoveTo moves a Camera to a position given by x, y, and z coordinates.
func (s *SLR2) MoveTo(pos geom.Vec) *SLR2 {
	s.position = pos
	fmt.Println("MoveTo")
	s.transform()
	return s
}

func LookMatrix(o geom.Vec, to geom.Vec) *geom.Mtx {
	f, _ := o.Minus(to).Unit() // forward
	r, _ := zAxis.Cross(f)     // right
	u, _ := f.Cross(r)         // up
	orient := geom.NewMat(
		r.X, u.X, f.X, 0,
		r.Y, u.Y, f.Y, 0,
		r.Z, u.Z, f.Z, 0,
		0, 0, 0, 1,
	)
	fmt.Printf("\nf: %#v\nr: %#v\nu: %#v\norient: %#v\n", f, r, u, orient)
	return geom.Shift(o).Mult(orient)
}

func (s *SLR2) transform() {
	s.trans = LookMatrix(s.position, s.target)
	s.inv = s.trans.Inverse()
}

func (s *SLR2) invisible(point geom.Vec) bool {
	projectedPoint := s.inv.MultPoint(point)
	//fmt.Printf("\npoint: %#v\nprojectedPoint: %#v\ncameraSpaceTransform: %#v\n", point, projectedPoint, cameraSpaceTransform)
	factor := tan(s.FOV * 1.1 / 360 * pi)
	if projectedPoint.X < projectedPoint.Z*factor*s.AspectRatio || projectedPoint.X > -projectedPoint.Z*factor*s.AspectRatio {
		return true
	}
	if projectedPoint.Y < projectedPoint.Z*factor || projectedPoint.Y > -projectedPoint.Z*factor {
		return true
	}
	return false
	if projectedPoint.Z > 0.0 {
		return true
	}
	if projectedPoint.Z < -s.position.Len() {
		return true
	}
	return false
}

func circle(x float64) geom.Vec {
	return geom.Vec{sin(x), cos(x), 0}
}

func lipTexture(u, t float64) float64 {
	return sin(u + 2*strength(5, t)*sin(u+2*strength(7, t)*sin(u)) + 2*strength(11, t)*sin(2*u) + 2*strength(13, t)*sin(3*u))
}

func bowl(thickness, insideTexture, outsideTexture, u, v, t float64) geom.Vec {
	width := 1.0 + .1*strength(3, t)*pow(sin(v/2), 10)*pow(spow(lipTexture(u, t), pow(3, sin(2*t)))/2+.5, pow(3, sin(3*t)))
	height := sin(t)*.15 + .35 + .1*strength(2, t)*pow(sin(v/2), 10)*pow(spow(lipTexture(u, t), pow(3, sin(2*t)))/2+.5, pow(3, sin(3*t)))
	space := (cos(v/2-.7*sin(v))/2+.5)*(thickness+outsideTexture) + (.5-cos(v/2-.7*sin(v))/2)*insideTexture
	return geom.Vec{
		width * sin(u) * sin(v/2) * (1 + 1/height*space),
		width * cos(u) * sin(v/2) * (1 + 1/height*space),
		-height * cos(v-(sin(7*t)*.4+.5)*sin(2*v)) * (1 + 1/height*space),
	}
}

// maybe torusKnot should have a path input and for a regular torus knot it's a circle but for a cable know it's a torusKnot
func torusKnot(t, R, r float64, pInt, qInt int, path func(x float64) geom.Vec) geom.Vec {
	p := float64(pInt)
	q := float64(qInt)
	pathPoint := path(q * t)
	return geom.Vec{(R + r*cos(p*t)) * pathPoint.X, (R + r*cos(p*t)) * pathPoint.Y, r*sin(p*t) + pathPoint.Z}
}

func lissajousKnot(t float64, xN, yN, zN int) geom.Vec {
	return geom.Vec{sin(float64(xN) * t), sin(float64(yN) * t), cos(float64(zN) * t)}
}

func unitLissajousKnot(t float64, xN, yN, zN int) geom.Vec {
	point, _ := lissajousKnot(t, xN, yN, zN).Unit()
	return geom.Vec(point)
}

func outerKnot(t float64) geom.Vec {
	return torusKnot(t, 1, .25, 2, 3, circle)
}

func innerKnot(t float64) geom.Vec {
	return torusKnot(t, 1, .15, 3, 2, outerKnot)
}

func cameraPath(t float64) geom.Vec {
	return geom.Vec{sin(41*t+.4) * .75, sin(2*t+1.3) * .75, 1.75 + sin(61*t+2.2)*.25}
}

func focusPath(t float64) geom.Vec {
	return geom.Vec{0, 0, 0}
}

func knot(t float64) geom.Vec {
	return unitLissajousKnot(t, 19, 20, 21)
}

func sphere(u, v, t float64) geom.Vec {
	return geom.Vec{
		sin(v/2.0) * cos(u),
		sin(v/2.0) * sin(u),
		cos(v / 2.0),
	}
}

func shapeTexture(f, a, t float64, loc geom.Vec) float64 {
	loc = loc.Scaled(f * 2 * pi)
	loc.X = abs(loc.X)
	loc.Y = abs(loc.Y)
	loc.Z = abs(loc.Z)
	return sin(
		a*strengthT[13]*sin(a*strengthT[41]*loc.Z) +
			a*strengthT[13]*sin(a*strengthT[41]*loc.Y) +
			a*strengthT[13]*sin(a*strengthT[41]*loc.X) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.X+a*strengthT[17]*sin(a*strengthT[43]*3*loc.Y)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.X+a*strengthT[17]*sin(a*strengthT[43]*3*loc.Z)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Y+a*strengthT[17]*sin(a*strengthT[43]*3*loc.X)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Y+a*strengthT[17]*sin(a*strengthT[43]*3*loc.Z)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Z+a*strengthT[17]*sin(a*strengthT[43]*3*loc.X)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Z+a*strengthT[17]*sin(a*strengthT[43]*3*loc.Y)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.X-a*strengthT[17]*sin(a*strengthT[43]*3*loc.Y)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.X-a*strengthT[17]*sin(a*strengthT[43]*3*loc.Z)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Y-a*strengthT[17]*sin(a*strengthT[43]*3*loc.X)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Y-a*strengthT[17]*sin(a*strengthT[43]*3*loc.Z)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Z-a*strengthT[17]*sin(a*strengthT[43]*3*loc.X)) +
			a*strengthT[5]*sin(a*strengthT[37]*2*loc.Z-a*strengthT[17]*sin(a*strengthT[43]*3*loc.Y)))
}

func cube(u, v, t float64) geom.Vec {
	a := sin(t)*.2 + .25
	return geom.Vec{
		sin(v/2.0+a*sin(v)) * cos(u-a*sin(2*u)),
		sin(v/2.0+a*sin(v)) * sin(u+a*sin(2*u)),
		cos(v/2.0 - a*sin(v)),
	}
}

func shape(u, v, t float64) geom.Vec {
	return cube(u, v, t)
}

func strength2(x float64) float64 {
	return pow(2, sin(x)*2)
}

// Everything below that depends only on t is computed once per frame by
// setFrameConstants, so the hot loops don't redo hundreds of pow/sin per point.
var strengthT [64]float64 // strengthT[n] == strength(n, t)
var foldK [7]float64      // texture2's a*strength2(...) coefficients
var foldShapeExp, foldOutExp float64
var weaveAmp, yarnR, yarnA, yarnZScale float64

func setFrameConstants() {
	for n := range strengthT {
		strengthT[n] = strength(n, t)
	}
	a := .75
	minT := pi * 1.45
	maxT := pi * 1.55
	t2 := minT + t/2/pi*(maxT-minT)
	foldK = [7]float64{
		a * strength2(.1+17*t2), a * strength2(.2+11*t2), a * strength2(.3+13*t2), a * strength2(.4+2*t2),
		a * strength2(.5+7*t2), a * strength2(.6+3*t2), a * strength2(.7+5*t2),
	}
	foldShapeExp = pow(2, sin(13*t+.5))
	foldOutExp = pow(2, cos(47*t+1.1))
	yarnZScale = pow(2, cos(3*t+2.3)-1) // yarn thickness (and weave height) relative to width
	weaveAmp = .01 * pow(2, sin(53*t+.8)-1) * yarnZScale
	yarnR = .003 + .001*sin(29*t+1.7)
	yarnA = .3 * sin(79*t+.9)
}

func texture2(u, v float64) float64 {
	k := &foldK
	return sin(
		10*u + k[0]*sin(
			2*u+k[1]*sin(3*u)) + k[2]*sin(
			2*v+k[3]*sin(-v)) + k[4]*sin(
			5*u-v) + k[5]*sin(7*u-v) + k[6]*sin(v-3*u))
}

func unit(a geom.Vec) geom.Vec {
	d, _ := a.Unit()
	return geom.Vec(d)
}

// Height of the folded cloth over flat position (x, y).
func foldHeight(x, y float64) float64 {
	return .1 * pow(spow(texture2((x-y)*pi, (x+y)*pi), foldShapeExp)/2+.5, foldOutExp)
}

// Unit normal of the folded cloth surface z = foldHeight(x, y).
func foldNormal(x, y float64) geom.Vec {
	const e = 1e-6
	hx := (foldHeight(x+e, y) - foldHeight(x-e, y)) / (2 * e)
	hy := (foldHeight(x, y+e) - foldHeight(x, y-e)) / (2 * e)
	return unit(geom.Vec{-hx, -hy, 1})
}

const weaveFreq = 599*601 - 2

// Centerline of the single thread: the flat (599,601) Lissajous fabric path,
// lifted onto the folded cloth, with the over/under weave offset along the
// cloth normal. Folding the path (instead of displacing the finished tube)
// keeps every yarn cross-section perpendicular to the thread.
func threadCenter(v float64) (c, n geom.Vec) {
	x, y := -sin(599*v), cos(601*v)
	n = foldNormal(x, y)
	c = geom.Vec{x, y, foldHeight(x, y)}.Plus(n.Scaled(weaveAmp * sin(weaveFreq*v)))
	return
}

// Frame of the yarn cross-section at path parameter v. sinV lies in the
// cloth surface (yarn width), cosV is ~along the cloth normal (yarn thickness).
type rowFrame struct{ c, tan, cosV, sinV geom.Vec }

func threadFrame(v float64) rowFrame {
	// The weave term has ~360k periods over 2π, so the step has to be tiny
	// (weaveFreq*delta = .036 rad).
	const delta = 1e-7
	c, n := threadCenter(v)
	cp, _ := threadCenter(v + delta)
	cm, _ := threadCenter(v - delta)
	tan := unit(cp.Minus(cm))
	sinV := unit(tan.Cross(n))
	cosV := tan.Cross(sinV)
	return rowFrame{c, tan, cosV, sinV}
}

func (f *rowFrame) pos(u float64) geom.Vec {
	s2 := sin(2 * u)
	return f.c.Plus(f.cosV.Scaled(yarnR * yarnZScale * cos(u-yarnA*s2))).Plus(f.sinV.Scaled(yarnR * sin(u+yarnA*s2)))
}

// Point and outward normal on the yarn surface at angle u around the thread.
func (f *rowFrame) at(u float64) (p, nrm geom.Vec) {
	s2, c2 := math.Sincos(2 * u)
	pc, ps := u-yarnA*s2, u+yarnA*s2
	rc := yarnR * yarnZScale
	p = f.c.Plus(f.cosV.Scaled(rc * cos(pc))).Plus(f.sinV.Scaled(yarnR * sin(ps)))
	dp := f.cosV.Scaled(-rc * sin(pc) * (1 - 2*yarnA*c2)).Plus(f.sinV.Scaled(yarnR * cos(ps) * (1 + 2*yarnA*c2)))
	nrm = unit(f.tan.Cross(dp))
	return
}

func index2radians(index float64, n int) float64 {
	return index / float64(n) * pi * 2
}

// parallelChunks calls fn(lo, hi) over [0, n) in chunks across all cores.
func parallelChunks(n, chunk int, fn func(lo, hi int)) {
	var wg sync.WaitGroup
	var mu sync.Mutex
	next := 0
	for w := 0; w < runtime.NumCPU(); w++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for {
				mu.Lock()
				lo := next
				next += chunk
				mu.Unlock()
				if lo >= n {
					return
				}
				hi := lo + chunk
				if hi > n {
					hi = n
				}
				fn(lo, hi)
			}
		}()
	}
	wg.Wait()
}

func putF32(b []byte, f float64) {
	binary.LittleEndian.PutUint32(b, math.Float32bits(float32(f)))
}

// ---- Thin-film colour matching ----
//
// The material is now a blend of a plain dielectric and a thin-film one, with
// colour only from the film (and dispersion). To keep series165's colours, each
// texel's film thickness is chosen so the film's hue matches the hue the 165
// conductor had there.

// cie1931 is the CIE 1931 2° colour matching functions (Wyman, Sloan & Shirley's
// multi-lobe Gaussian fit), l in nm.
func cie1931(l float64) (x, y, z float64) {
	g := func(mu, s1, s2 float64) float64 {
		s := s1
		if l >= mu {
			s = s2
		}
		d := (l - mu) / s
		return math.Exp(-.5 * d * d)
	}
	x = 1.056*g(599.8, 37.9, 31.0) + .362*g(442.0, 16.0, 26.7) - .065*g(501.1, 20.4, 26.2)
	y = .821*g(568.8, 46.9, 40.5) + .286*g(530.9, 16.3, 31.1)
	z = 1.217*g(437.0, 11.8, 36.0) + .681*g(459.0, 26.0, 13.8)
	return
}

func xyzToLinearSRGB(x, y, z float64) [3]float64 {
	return [3]float64{
		3.2406*x - 1.5372*y - .4986*z,
		-.9689*x + 1.8758*y + .0415*z,
		.0557*x - .2040*y + 1.0570*z,
	}
}

// filmReflectance is the normal-incidence reflectance at wavelength l (nm) of
// the ambient → film → substrate stack (Airy formula, as in the mitsuba fork),
// for a film of optical thickness n_f·d. thin adds the second face and the
// internal reflections the way thindielectric does (r' = 2r/(1+r)).
func filmReflectance(l, optical, filmIor, substrateIor float64, thin bool) float64 {
	r01 := (1 - filmIor) / (1 + filmIor)
	r12 := (filmIor - substrateIor) / (filmIor + substrateIor)
	cp := cos(4 * pi * optical / l)
	R := (r01*r01 + r12*r12 + 2*r01*r12*cp) / (1 + r01*r01*r12*r12 + 2*r01*r12*cp)
	if thin {
		R = 2 * R / (1 + R)
	}
	return R
}

// filmRGB is the linear sRGB colour of the film's reflectance under an
// equal-energy white, white-balanced so a flat reflectance is neutral (the
// envmap is grey).
func filmRGB(optical, filmIor, substrateIor float64, thin bool) [3]float64 {
	var X, Y, Z, Xw, Yw, Zw float64
	for l := 380.0; l <= 780; l += 2 {
		x, y, z := cie1931(l)
		R := filmReflectance(l, optical, filmIor, substrateIor, thin)
		X, Y, Z = X+R*x, Y+R*y, Z+R*z
		Xw, Yw, Zw = Xw+x, Yw+y, Zw+z
	}
	c, w := xyzToLinearSRGB(X, Y, Z), xyzToLinearSRGB(Xw, Yw, Zw)
	return [3]float64{c[0] / w[0], c[1] / w[1], c[2] / w[2]}
}

// hueChroma is the HSV hue in [0, 1) and chroma (max − min) of c; a grey has
// chroma 0 and hue 0.
func hueChroma(c [3]float64) (h, chroma float64) {
	mx := math.Max(c[0], math.Max(c[1], c[2]))
	mn := math.Min(c[0], math.Min(c[1], c[2]))
	chroma = mx - mn
	if chroma <= 0 {
		return 0, 0
	}
	switch mx {
	case c[0]:
		h = (c[1] - c[2]) / chroma
	case c[1]:
		h = 2 + (c[2]-c[0])/chroma
	default:
		h = 4 + (c[0]-c[1])/chroma
	}
	h /= 6
	if h < 0 {
		h++
	}
	return
}

// color165 is the normal-incidence reflectance colour series165's conductor
// had for texture value tv: eta = k = tv^exps[i] per channel. That's what
// showed in its renders (roughly the complement of the texture's own RGB,
// since reflectance falls as eta = k rises toward ~.7).
func color165(tv float64, exps [3]float64) [3]float64 {
	var c [3]float64
	for i := range c {
		x := pow(tv, exps[i])
		c[i] = ((x-1)*(x-1) + x*x) / ((x+1)*(x+1) + x*x)
	}
	return c
}

const hueBins = 720

// filmLUT maps a hue bin to the optical thickness (nm) whose film colour has
// that hue. It searches 80-1400 nm in 1 nm steps, skipping thicknesses whose
// colour is under .35 of the most vivid one (their hue is weak and unstable).
// Of the thicknesses within 1 degree of the best hue match, it takes the one
// nearest preferred, so the frame's thickness sweep still picks which
// interference order is used.
type filmLUT struct {
	optical [hueBins]float64
	rgb     [hueBins][3]float64 // the matched film colour, for the preview
	maxErr  float64             // worst hue miss, in turns
}

func buildFilmLUT(preferred, filmIor, substrateIor float64, thin bool) *filmLUT {
	var opticals, hues, chromas []float64
	var colors [][3]float64
	maxChroma := 0.0
	for o := 80.0; o <= 1400; o++ {
		c := filmRGB(o, filmIor, substrateIor, thin)
		h, ch := hueChroma(c)
		opticals, hues, chromas, colors = append(opticals, o), append(hues, h), append(chromas, ch), append(colors, c)
		maxChroma = math.Max(maxChroma, ch)
	}
	lut := &filmLUT{}
	dist := make([]float64, len(opticals))
	for b := range lut.optical {
		target := (float64(b) + .5) / hueBins
		bestD := 2.0
		for i := range opticals {
			dist[i] = 2
			if chromas[i] < .35*maxChroma {
				continue
			}
			d := abs(hues[i] - target)
			if d > .5 {
				d = 1 - d
			}
			dist[i] = d
			bestD = math.Min(bestD, d)
		}
		best := -1
		for i := range opticals {
			if dist[i] <= bestD+1.0/360 && (best < 0 || abs(opticals[i]-preferred) < abs(opticals[best]-preferred)) {
				best = i
			}
		}
		lut.optical[b] = opticals[best]
		lut.rgb[b] = colors[best]
		lut.maxErr = math.Max(lut.maxErr, bestD)
	}
	return lut
}

// writePFM writes a single-channel float PFM. PFM rows run bottom to top
// (Mitsuba flips them back on reading), so file row j is texture row rows-1-j,
// matching the RGBE textures' orientation.
func writePFM(path string, cols, rows int, data []float32) {
	buf := make([]byte, cols*rows*4)
	for r := 0; r < rows; r++ {
		j := rows - 1 - r
		for col := 0; col < cols; col++ {
			binary.LittleEndian.PutUint32(buf[(j*cols+col)*4:], math.Float32bits(data[r*cols+col]))
		}
	}
	f, _ := os.Create(path)
	fmt.Fprintf(f, "Pf\n%d %d\n-1.0\n", cols, rows)
	f.Write(buf)
	f.Close()
}

// ---- Back instance ----

// affine is p -> m·p + tr.
type affine struct {
	m  [3][3]float64
	tr geom.Vec
}

func (a *affine) apply(p geom.Vec) geom.Vec {
	return geom.Vec{
		a.m[0][0]*p.X + a.m[0][1]*p.Y + a.m[0][2]*p.Z + a.tr.X,
		a.m[1][0]*p.X + a.m[1][1]*p.Y + a.m[1][2]*p.Z + a.tr.Y,
		a.m[2][0]*p.X + a.m[2][1]*p.Y + a.m[2][2]*p.Z + a.tr.Z,
	}
}

// matrix is the row-major 4x4 for Mitsuba's <matrix value="..."/>.
func (a *affine) matrix() string {
	return fmt.Sprintf("%v %v %v %v %v %v %v %v %v %v %v %v 0 0 0 1",
		a.m[0][0], a.m[0][1], a.m[0][2], a.tr.X,
		a.m[1][0], a.m[1][1], a.m[1][2], a.tr.Y,
		a.m[2][0], a.m[2][1], a.m[2][2], a.tr.Z)
}

// backInstanceTransform places the second copy of the cloth behind the first.
// Both options keep the folds (which run along (1,1,0), the camera's up)
// vertical, and both map the cloth square onto itself in its own plane:
//   - underside: 180° about the fold direction (1,1,0). z flips, so the copy
//     shows its underside; left and right swap, top and bottom stay.
//   - otherwise: 180° about the cloth normal z, (x,y) -> (-x,-y). Same side;
//     left/right and top/bottom both swap.
//
// Both are rotations, not mirrors, so winding and the interior medium stay
// right. The copy is then scaled by s about the camera, which maps the view
// frustum onto itself, so it fills the frame exactly as it would in front.
// s puts its highest point gap below the front's lowest; m is how far the
// yarn reaches past the fold surface, which spans z 0 to .1.
func backInstanceTransform(cam geom.Vec, underside bool, gap, m float64) (back affine, s float64) {
	var R [3][3]float64
	backTop := m // underside: the copy spans z -.1-m to m
	if underside {
		R = [3][3]float64{{0, 1, 0}, {1, 0, 0}, {0, 0, -1}} // 2aaᵀ − I, a = (1,1,0)/√2
	} else {
		R = [3][3]float64{{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}}
		backTop = .1 + m
	}
	// z' = z − (s−1)(cam.Z − z); want backTop' = −m − gap.
	s = 1 + (backTop+m+gap)/(cam.Z-backTop)
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			back.m[i][j] = s * R[i][j]
		}
	}
	back.tr = cam.Scaled(1 - s) // p -> cam + s·(R·p − cam)
	return
}

// ---- View camera focus ----
//
// The fork's viewcamera rotates the plane of focus itself when the lens
// standard is tilted/swung (Scheimpflug), so it can lie on the front cloth's
// mid-plane even though the cloth is tilted to the view. Chief rays still pass
// through the lens centre, so the framing is the same as a pinhole's.

type mat3 [3][3]float64

func (a mat3) mul(b mat3) (c mat3) {
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			for k := 0; k < 3; k++ {
				c[i][j] += a[i][k] * b[k][j]
			}
		}
	}
	return
}

func (a mat3) apply(v geom.Vec) geom.Vec {
	return geom.Vec{
		a[0][0]*v.X + a[0][1]*v.Y + a[0][2]*v.Z,
		a[1][0]*v.X + a[1][1]*v.Y + a[1][2]*v.Z,
		a[2][0]*v.X + a[2][1]*v.Y + a[2][2]*v.Z,
	}
}

func (a mat3) transpose() (t mat3) {
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			t[i][j] = a[j][i]
		}
	}
	return
}

// rotX and rotY are Mitsuba's right-handed rotate(axis, degrees).
func rotX(deg float64) mat3 {
	s, c := math.Sincos(deg * pi / 180)
	return mat3{{1, 0, 0}, {0, c, -s}, {0, s, c}}
}

func rotY(deg float64) mat3 {
	s, c := math.Sincos(deg * pi / 180)
	return mat3{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}
}

// lookatToWorld is Mitsuba's <lookat>: camera +x = left, +y = up, +z = forward.
func lookatToWorld(origin, target, up geom.Vec) mat3 {
	dir := unit(target.Minus(origin))
	left := unit(up.Cross(dir))
	newUp := dir.Cross(left)
	return mat3{{left.X, newUp.X, dir.X}, {left.Y, newUp.Y, dir.Y}, {left.Z, newUp.Z, dir.Z}}
}

// normPlane scales n·p + d = 0 to unit n with d < 0 (the lens, at the
// origin, on the negative side).
func normPlane(n geom.Vec, d float64) (geom.Vec, float64) {
	l := n.Len()
	n, d = n.Scaled(1/l), d/l
	if d > 0 {
		n, d = n.Scaled(-1), -d
	}
	return n, d
}

// conjugatePlane is the viewcamera plugin's closed-form plane of focus, in
// camera space, with only front tilt/swing (degrees) and bellows b.
func conjugatePlane(f, b, tilt, swing float64) (geom.Vec, float64) {
	R := rotY(swing).mul(rotX(tilt))
	Rinv := R.transpose()
	filmP := Rinv.apply(geom.Vec{0, 0, -b})
	filmN := Rinv.apply(geom.Vec{0, 0, 1})
	k := filmN.Dot(filmP)
	n := geom.Vec{-f * filmN.X, -f * filmN.Y, -f*filmN.Z - k}
	return normPlane(R.apply(n), f*k)
}

// solveFocus finds the front tilt, swing (degrees) and bellows that put the
// plane of focus on the camera-space plane n·p + d = 0, by Newton's method.
func solveFocus(f float64, n geom.Vec, d float64) (tilt, swing, b, residual float64) {
	n, d = normPlane(n, d)
	resid := func(x [3]float64) [3]float64 {
		cn, cd := conjugatePlane(f, x[2], x[0], x[1])
		return [3]float64{cn.X - n.X, cn.Y - n.Y, cd - d}
	}
	axial := -d / n.Z // distance along the axis to the plane
	x := [3]float64{0, 0, 1 / (1/f - 1/axial)}
	for iter := 0; iter < 50; iter++ {
		r := resid(x)
		var J mat3
		steps := [3]float64{1e-6, 1e-6, 1e-9}
		for j := 0; j < 3; j++ {
			xp, xm := x, x
			xp[j] += steps[j]
			xm[j] -= steps[j]
			rp, rm := resid(xp), resid(xm)
			for i := 0; i < 3; i++ {
				J[i][j] = (rp[i] - rm[i]) / (2 * steps[j])
			}
		}
		// Solve J·dx = r (Cramer's rule).
		det := func(m mat3) float64 {
			return m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1]) - m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0]) + m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0])
		}
		D := det(J)
		for j := 0; j < 3; j++ {
			Jj := J
			for i := 0; i < 3; i++ {
				Jj[i][j] = r[i]
			}
			x[j] -= det(Jj) / D
		}
	}
	r := resid(x)
	return x[0], x[1], x[2], math.Max(abs(r[0]), math.Max(abs(r[1]), abs(r[2])))
}

type scanStats struct {
	numTriangles             int
	uHistogram, vHistogram   [101]int
	totalWidth, totalHeight  float64
	minDistance, maxDistance float64
	maxX, maxY, maxZ, minZ   float64
	minU, minV, maxU, maxV   int
}

func newScanStats() scanStats {
	return scanStats{minDistance: 100, minZ: 1, minU: 5000, minV: 5000}
}

func (s *scanStats) merge(o *scanStats) {
	s.numTriangles += o.numTriangles
	for i := range s.uHistogram {
		s.uHistogram[i] += o.uHistogram[i]
		s.vHistogram[i] += o.vHistogram[i]
	}
	s.totalWidth += o.totalWidth
	s.totalHeight += o.totalHeight
	s.minDistance = math.Min(s.minDistance, o.minDistance)
	s.maxDistance = math.Max(s.maxDistance, o.maxDistance)
	s.maxX = math.Max(s.maxX, o.maxX)
	s.maxY = math.Max(s.maxY, o.maxY)
	s.maxZ = math.Max(s.maxZ, o.maxZ)
	s.minZ = math.Min(s.minZ, o.minZ)
	if o.minU < s.minU {
		s.minU = o.minU
	}
	if o.minV < s.minV {
		s.minV = o.minV
	}
	if o.maxU > s.maxU {
		s.maxU = o.maxU
	}
	if o.maxV > s.maxV {
		s.maxV = o.maxV
	}
}

func renderSurfaces(frame int, pixels int, maxSubdivisions int, dt float64, desiredTriangles int, aspectRatio float64, height int, samples int, numRows int) {
	frameNumber = frame
	width := int(aspectRatio * float64(height))
	// offset so frame 0 isn't the degenerate t = 0 (every sin(k*t) = 0)
	t = 1 + float64(frameNumber)*dt
	envSize := int(pow(float64(desiredTriangles), .5))
	cameraLoc := cameraPath(t)
	focusPoint := focusPath(t)
	c := NewSLR2().MoveTo(cameraLoc).LookAt(focusPoint)
	c.FOV = 35
	c.AspectRatio = aspectRatio
	distance := cameraLoc.Minus(focusPoint).Len()
	fmt.Printf("\ncameraLoc: %v\nfocusPoint: %v\ndistance: %v\nt: %#v\n", cameraLoc, focusPoint, distance, t, c)
	nU := int(float64(pixels) / distance * 3)
	if nU > maxSubdivisions {
		nU = maxSubdivisions
	}
	nV := nU
	setFrameConstants()

	// Second, flipped instance of the cloth just behind the first. A vertex is
	// kept if it's visible in either placement.
	// Even pairs of frames show the underside, odd pairs the 180° rotation.
	backUnderside := (frameNumber/2)%2 == 0
	backGap := .05 + .1*(sin(101*t+.5)/2+.5)
	yarnReach := yarnR + weaveAmp // full width: on steep walls the yarn's wide side is vertical
	back, backS := backInstanceTransform(cameraLoc, backUnderside, backGap, yarnReach)
	fmt.Printf("back instance: underside %v, push-back %v (gap %v)\n", backUnderside, backS, backGap)
	keep := func(p geom.Vec) bool { return !c.invisible(p) || !c.invisible(back.apply(p)) }

	// Coarse 5000x5000 visibility scan to size the real mesh. The thread frame
	// depends only on v, so build it once per row (plus row -1 for vertexBelow).
	const scanN = 5000
	scanFrames := make([]rowFrame, scanN+2) // scanFrames[vIndex+1]
	parallelChunks(scanN+2, 64, func(lo, hi int) {
		for i := lo; i < hi; i++ {
			scanFrames[i] = threadFrame(index2radians(float64(i-1), scanN))
		}
	})
	stats := newScanStats()
	var statsMu sync.Mutex
	parallelChunks(scanN+1, 16, func(lo, hi int) {
		local := newScanStats()
		for vIndex := lo; vIndex < hi; vIndex++ {
			f := &scanFrames[vIndex+1]
			below := &scanFrames[vIndex]
			vertexLeft := f.pos(index2radians(-1, scanN))
			for uIndex := 0; uIndex <= scanN; uIndex++ {
				u := index2radians(float64(uIndex), scanN)
				vertex := f.pos(u)
				if keep(vertex) {
					local.numTriangles++
					local.uHistogram[uIndex/50]++
					local.vHistogram[vIndex/50]++
					local.totalWidth += vertex.Minus(vertexLeft).Len()
					local.totalHeight += vertex.Minus(below.pos(u)).Len()
					local.minDistance = math.Min(local.minDistance, vertex.Len())
					local.maxDistance = math.Max(local.maxDistance, vertex.Len())
					local.maxX = math.Max(local.maxX, math.Abs(vertex.X))
					local.maxY = math.Max(local.maxY, math.Abs(vertex.Y))
					local.maxZ = math.Max(local.maxZ, math.Abs(vertex.Z))
					local.minZ = math.Min(local.minZ, vertex.Z)
					if local.minU > uIndex {
						local.minU = uIndex
					}
					if local.minV > vIndex {
						local.minV = vIndex
					}
					if local.maxU < uIndex {
						local.maxU = uIndex
					}
					if local.maxV < vIndex {
						local.maxV = vIndex
					}
				}
				vertexLeft = vertex
			}
		}
		statsMu.Lock()
		stats.merge(&local)
		statsMu.Unlock()
	})
	numTriangles := stats.numTriangles
	totalWidth, totalHeight := stats.totalWidth, stats.totalHeight
	minU, maxU, minV, maxV := stats.minU, stats.maxU, stats.minV, stats.maxV
	minZ := stats.minZ
	fmt.Println(stats.uHistogram)
	fmt.Println(stats.vHistogram)
	fmt.Printf("minDistance: %v, maxDistance: %v, distance: %v, len: %v, maxX: %v, maxY: %v, maxZ: %v, minZ: %v\n", stats.minDistance, stats.maxDistance, distance, cameraLoc.Len(), stats.maxX, stats.maxY, stats.maxZ, minZ)
	ratio := totalWidth / totalHeight
	fmt.Println(totalWidth, totalHeight, ratio)
	fmt.Println(numTriangles)
	nU = int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * 5000)
	nV = int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * 5000)
	startUIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * float64(minU))
	endUIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * float64(maxU))
	startVIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * float64(minV))
	endVIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * float64(maxV))
	fmt.Printf(
		"distance from center: %v, distance from focal point: %v, nU: %v, nV: %v, startUIndex: %v, endUIndex: %v, startVIndex: %v, endVIndex: %v\nU*V: %v, percent: %v\n",
		cameraLoc.Len(), distance, nU, nV, startUIndex, endUIndex, startVIndex, endVIndex, (endUIndex-startUIndex)*(endVIndex-startVIndex), (endVIndex-startVIndex)*100/nV)

	// Real mesh. Rows (v) are generated in parallel blocks, then written in
	// order so vertex indices are assigned sequentially.
	nCols := endUIndex - startUIndex + 1
	nRows := endVIndex - startVIndex + 1
	texCols := endUIndex - startUIndex
	texRows := endVIndex - startVIndex
	vertexIndicies := make([]int32, nRows*nCols) // [row*nCols+col], -1 = culled
	blendArray := make([]float32, texCols*texRows*3)
	textureArray := make([]float32, texCols*texRows*3)
	numVerticies := 0
	plyDataPath := fmt.Sprintf("data/%v.data.ply", frameNumber)
	plyData, _ := os.Create(plyDataPath)
	PlyDataBuffered := bufio.NewWriterSize(plyData, 1<<22)
	const vertexBytes = 32
	textureA := .75 - cos(7*t+.6)*.5
	textureExp := pow(10, sin(83*t+2.0))
	texExps := [3]float64{pow(2, cos(59*t+1.4)), pow(2, sin(19*t+.2)), pow(2, -cos(89*t+2.6))}

	// Material: even frames thindielectric, odd frames dielectric. The index
	// sweeps log-wise from 1.0001 (191's near-invisible sheets) to 1.5.
	thin := frameNumber%2 == 0
	bsdfType := "dielectric"
	if thin {
		bsdfType = "thindielectric"
	}
	intIor := 1 + pow(10, -2.15+1.85*cos(11*t+.3))
	// The film is kept at least .3 above the substrate: where they match, the
	// film-substrate interface vanishes and so does the colour.
	filmIor := intIor + .3 + (sin(97*t+1.2)/2+.5)*1.0
	// Preferred optical thickness for the hue match (191's 100-750 nm sweep).
	opticalBase := 100 + (sin(5*t+5.4)/2+.5)*650
	// Dispersion as 191: delta n from .005 to .025; the Abbe number follows.
	dispStrength := .005 + (sin(43*t+3.6)/2+.5)*.020
	abbe := (intIor - 1) / dispStrength
	// Medium as 191 (albedo 0-1, g back- to forward-scattering), but sigma_t
	// is set by the optical depth across one yarn's thickness, 10^-3 to 10:
	// 191's raw 1e-8-1 range would be invisible in yarn ~.003 thick.
	albedo := sin(71*t+6)/2 + .5
	opticalDepth := pow(10, sin(17*t+.9)*2-1)
	sigmaT := opticalDepth / (2 * yarnR * yarnZScale)
	g := cos(37*t+3.1) * .95
	fmt.Printf("albedo: %v, sigma_t: %v (optical depth per yarn %v), g: %v\n", albedo, sigmaT, opticalDepth, g)
	lut := buildFilmLUT(opticalBase, filmIor, intIor, thin)
	fmt.Printf("bsdf: %v, int_ior: %v, film_ior: %v, optical base: %v nm, dispersion: %v, abbe: %v, worst hue miss: %.1f°\n",
		bsdfType, intIor, filmIor, opticalBase, dispStrength, abbe, lut.maxErr*360)
	weightArray := make([]float32, texCols*texRows)    // blendbsdf weight: 0 plain, 1 film
	thicknessArray := make([]float32, texCols*texRows) // physical film thickness, nm
	const blockRows = 1 << 15
	block := make([]byte, blockRows*nCols*vertexBytes)
	visible := make([]bool, blockRows*nCols)
	for blockStart := 0; blockStart < nRows; blockStart += blockRows {
		blockEnd := blockStart + blockRows
		if blockEnd > nRows {
			blockEnd = nRows
		}
		parallelChunks(blockEnd-blockStart, 256, func(lo, hi int) {
			for r := blockStart + lo; r < blockStart+hi; r++ {
				vIndex := startVIndex + r
				f := threadFrame(index2radians(float64(vIndex), nV))
				vCoord := index2radians(float64(vIndex-startVIndex), endVIndex-startVIndex) / pi / 2
				for col := 0; col < nCols; col++ {
					uIndex := startUIndex + col
					vertex, normal := f.at(index2radians(float64(uIndex), nU))
					k := (r-blockStart)*nCols + col
					if r < texRows && col < texCols {
						loc := vertex.Scaled(2 * pi)
						textureValue := pow(spow(shapeTexture(1, textureA, t, loc), .1)/2+.5, textureExp)
						i := r*texCols + col
						weightArray[i] = float32(textureValue)
						// Film thickness from the hue 165's conductor had here; where
						// that was grey there's no hue to match, so no film.
						var preview [3]float64
						if h, ch := hueChroma(color165(textureValue, texExps)); ch > 1e-9 {
							b := int(h*hueBins) % hueBins
							thicknessArray[i] = float32(lut.optical[b] / filmIor)
							preview = lut.rgb[b]
						}
						ti := i * 3
						blendArray[ti], blendArray[ti+1], blendArray[ti+2] = float32(textureValue), float32(textureValue), float32(textureValue)
						// preview of the film colour, scaled up by the weight
						m := math.Max(preview[0], math.Max(preview[1], preview[2]))
						for k := 0; k < 3; k++ {
							if m > 0 {
								textureArray[ti+k] = float32(preview[k] / m * textureValue)
							}
						}
					}
					visible[k] = keep(vertex)
					if !visible[k] {
						continue
					}
					b := block[k*vertexBytes:]
					putF32(b[0:], vertex.X)
					putF32(b[4:], vertex.Y)
					putF32(b[8:], vertex.Z)
					putF32(b[12:], normal.X)
					putF32(b[16:], normal.Y)
					putF32(b[20:], normal.Z)
					putF32(b[24:], index2radians(float64(uIndex-startUIndex), endUIndex-startUIndex)/pi/2)
					putF32(b[28:], vCoord)
				}
			}
		})
		for k := 0; k < (blockEnd-blockStart)*nCols; k++ {
			if !visible[k] {
				vertexIndicies[blockStart*nCols+k] = -1
				continue
			}
			vertexIndicies[blockStart*nCols+k] = int32(numVerticies)
			numVerticies++
			PlyDataBuffered.Write(block[k*vertexBytes : (k+1)*vertexBytes])
		}
	}
	envmapArray := []float32{}
	numFaces := 0
	var faceBuf [26]byte
	faceBuf[0], faceBuf[13] = 3, 3
	for r := 0; r < texRows; r++ {
		for col := 0; col < texCols; col++ {
			topRight := vertexIndicies[r*nCols+col]
			topLeft := vertexIndicies[r*nCols+col+1]
			botRight := vertexIndicies[(r+1)*nCols+col]
			botLeft := vertexIndicies[(r+1)*nCols+col+1]
			if topRight == -1 || topLeft == -1 || botRight == -1 || botLeft == -1 {
				continue
			}
			binary.LittleEndian.PutUint32(faceBuf[1:], uint32(topRight))
			binary.LittleEndian.PutUint32(faceBuf[5:], uint32(botLeft))
			binary.LittleEndian.PutUint32(faceBuf[9:], uint32(topLeft))
			binary.LittleEndian.PutUint32(faceBuf[14:], uint32(topRight))
			binary.LittleEndian.PutUint32(faceBuf[18:], uint32(botRight))
			binary.LittleEndian.PutUint32(faceBuf[22:], uint32(botLeft))
			PlyDataBuffered.Write(faceBuf[:])
			numFaces += 2
		}
	}
	for vIndex := 0; vIndex < envSize; vIndex++ {
		for uIndex := 0; uIndex < envSize; uIndex++ {
			u := float64(uIndex) / float64(envSize) * 2 * pi
			v := float64(vIndex) / float64(envSize) * pi
			power := 2 * pow(10, sin(73*t+1.9)/2+.5)
			envmapValue := float32(pow(sin(u/2), power) * pow(sin(v), power))
			envmapArray = append(envmapArray, envmapValue, envmapValue, envmapValue)
		}
	}

	fmt.Println("Mitsuba!")
	PlyDataBuffered.Flush()
	tmpl, _ := template.New("some template").Parse(`
ply
format binary_little_endian 1.0
element vertex {{ .NumVertices }}
property float32 x
property float32 y
property float32 z
property float32 nx
property float32 ny
property float32 nz
property float32 u
property float32 v
element face {{ .NumFaces }}
property list uint8 int32 vertex_index
end_header
`)
	plyHeaderPath := fmt.Sprintf("data/%v.header.ply", frameNumber)
	envPath := fmt.Sprintf("data/%v.rgbe", frameNumber)
	blendPath := fmt.Sprintf("data/%v.blend.rgbe", frameNumber)
	texturePath := fmt.Sprintf("data/%v.texture.rgbe", frameNumber)
	plyHeader, _ := os.Create(plyHeaderPath)
	mesh := MeshType{}
	mesh.NumVertices = numVerticies
	mesh.NumFaces = numFaces
	tmpl.Execute(plyHeader, mesh)
	envmap, _ := os.Create(envPath)
	rgbe.Encode(envmap, envSize, envSize, envmapArray)
	blend, _ := os.Create(blendPath)
	rgbe.Encode(blend, endUIndex-startUIndex, endVIndex-startVIndex, blendArray)
	texture, _ := os.Create(texturePath)
	rgbe.Encode(texture, endUIndex-startUIndex, endVIndex-startVIndex, textureArray)
	writePFM("mitsuba.blend.pfm", texCols, texRows, weightArray)
	writePFM("mitsuba.thickness.pfm", texCols, texRows, thicknessArray)
	// View camera: plane of focus on the front cloth's mid-plane (halfway up
	// the folds), aperture sized so the front's fold crests and troughs (±.05
	// off that plane) blur frontBlur of the frame width. The back copy, .1-.3
	// off the plane, blurs 2-6 times as much.
	const focalLength = .05
	const foldMid = .05
	const frontBlur = 1.5 / 2048
	toWorld := lookatToWorld(cameraLoc, focusPoint, geom.Vec{1, 1, 0})
	camN := toWorld.transpose().apply(geom.Vec{0, 0, 1})
	camD := cameraLoc.Z - foldMid
	frontTilt, frontSwing, bellows, focusResidual := solveFocus(focalLength, camN, camD)
	pn, pd := normPlane(camN, camD)
	axial := -pd / pn.Z
	tanHalf := tan(c.FOV / 360 * pi)
	filmWidth := 2 * bellows * tanHalf // fov_axis "larger", as thinlens had
	if aspectRatio < 1 {
		filmWidth *= aspectRatio
	}
	frameWidth := 2 * axial * tanHalf
	apertureRadius := frontBlur * frameWidth * axial / (2 * foldMid)
	fmt.Printf("viewcamera: tilt %v, swing %v, bellows %v, film width %v, axial focus %v, aperture %v (f/%.2f), residual %v\n",
		frontTilt, frontSwing, bellows, filmWidth, axial, apertureRadius, focalLength/(2*apertureRadius), focusResidual)

	sensorFile, _ := os.Create("sensor.xml")

	type sensor struct {
		Camera                                                           geom.Vec
		LookAt                                                           geom.Vec
		FOV                                                              float64
		Height                                                           int
		Width                                                            int
		Samples                                                          int
		EnvX                                                             float64
		EnvY                                                             float64
		EnvZ                                                             float64
		BSDF                                                             string
		IntIOR                                                           float64
		FilmIOR                                                          float64
		Abbe                                                             float64
		Albedo                                                           float64
		SigmaT                                                           float64
		G                                                                float64
		Back                                                             string
		FocalLength, Bellows, FilmWidth, FrontTilt, FrontSwing, Aperture float64
	}
	sensorTemplate, _ := template.New("some template").Parse(`
<scene version="2.0.0">
    <sensor type="viewcamera" id="Camera-camera">
        <float name="focal_length" value="{{ .FocalLength }}"/>
        <float name="bellows_extension" value="{{ .Bellows }}"/>
        <float name="film_width" value="{{ .FilmWidth }}"/>
        <float name="front_tilt" value="{{ .FrontTilt }}"/>
        <float name="front_swing" value="{{ .FrontSwing }}"/>
        <float name="aperture_radius" value="{{ .Aperture }}"/>
        <boolean name="falloff" value="false"/>
        <transform name="to_world">
            <lookat origin="{{ .Camera.X }}, {{ .Camera.Y }}, {{ .Camera.Z }}" target="{{ .LookAt.X }}, {{ .LookAt.Y }}, {{ .LookAt.Z }}" up="1, 1, 0"/>
        </transform>

        <sampler type="multijitter">
            <integer name="sample_count" value="{{ .Samples }}"/>
        </sampler>

        <film type="hdrfilm" id="film">
            <integer name="width" value="{{ .Width }}"/>
            <integer name="height" value="{{ .Height }}"/>
            <rfilter type="lanczos"/>
        </film>
    </sensor>
    <emitter type="envmap" id="Area_002-light">
        <string name="filename" value="mitsuba.rgbe"/>
        <float name="scale" value="1"/>
        <transform name="to_world">
            <rotate value="1, 0, 0" angle="{{ .EnvX }}"/>
            <rotate value="0, 1, 0" angle="{{ .EnvY }}"/>
            <rotate value="0, 0, 1" angle="{{ .EnvZ }}"/>
        </transform>
    </emitter>
	<integrator type="nanscrub">
        <integrator type="volpathmis">
            <integer name="max_depth" value="16"/>
        </integrator>
	</integrator>
    <medium id="medium1" type="homogeneous">
        <float name="albedo" value="{{ .Albedo }}"/>
        <float name="sigma_t" value="{{ .SigmaT }}"/>
        <phase type="hg">
            <float name="g" value="{{ .G }}"/>
        </phase>
    </medium>
   <shape type="shapegroup" id="cloth">
   <shape type="ply">
        <string name="filename" value="mitsuba.ply"/>
		<bsdf type="blendbsdf">
			<texture type="bitmap" name="weight">
				<string name="filename" value="mitsuba.blend.pfm"/>
				<boolean name="raw" value="true"/>
			</texture>
			<bsdf type="{{ .BSDF }}">
				<float name="int_ior" value="{{ .IntIOR }}"/>
				<float name="ext_ior" value="1"/>
				<float name="abbe" value="{{ .Abbe }}"/>
			</bsdf>
			<bsdf type="{{ .BSDF }}">
				<texture type="bitmap" name="film_thickness">
					<string name="filename" value="mitsuba.thickness.pfm"/>
					<boolean name="raw" value="true"/>
				</texture>
				<float name="film_ior" value="{{ .FilmIOR }}"/>
				<float name="int_ior" value="{{ .IntIOR }}"/>
				<float name="ext_ior" value="1"/>
				<float name="abbe" value="{{ .Abbe }}"/>
			</bsdf>
		</bsdf>
        <ref id="medium1" name="interior"/>
    </shape>
   </shape>
   <shape type="instance">
        <ref id="cloth"/>
   </shape>
   <shape type="instance">
        <ref id="cloth"/>
        <transform name="to_world">
            <matrix value="{{ .Back }}"/>
        </transform>
   </shape>
</scene>
`)

	sensorTemplate.Execute(sensorFile, sensor{
		Camera:      cameraLoc,
		LookAt:      focusPoint,
		FOV:         c.FOV,
		Height:      height,
		Width:       width,
		Samples:     samples,
		EnvX:        0,
		EnvY:        sin(23*t+.7) * 120,
		EnvZ:        sin(31*t+2.9) * 179,
		BSDF:        bsdfType,
		IntIOR:      intIor,
		FilmIOR:     filmIor,
		Abbe:        abbe,
		Albedo:      albedo,
		SigmaT:      sigmaT,
		G:           g,
		Back:        back.matrix(),
		FocalLength: focalLength, Bellows: bellows, FilmWidth: filmWidth,
		FrontTilt: frontTilt, FrontSwing: frontSwing, Aperture: apertureRadius,
	})
}

func main() {
	frame := flag.Int("frame", 0, "Specify frame")
	pixels := flag.Int("pixels", 256, "Specify height and width of generated image")
	maxSubdivisions := flag.Int("maxsubdivisions", 1000, "Max subdivisions")
	maxFrames := flag.Int("maxframes", 256, "Max frames")
	desiredTriangles := flag.Int("desiredtriangles", 0, "The desired number of triangles to render")
	aspectRatio := flag.Float64("aspectratio", 13.0/19.0, "Aspect ratio")
	height := flag.Int("height", 6080, "Height")
	samples := flag.Int("samples", 360, "Samples")
	numRows := flag.Int("numrows", 1, "Number rows")
	flag.Parse()
	fmt.Printf("frame: %v, pixels: %v, maxSubdivisions: %v, maxFrames: %v\n", *frame, *pixels, *maxSubdivisions, *maxFrames)
	dt := pi * 2 / float64(*maxFrames)
	renderSurfaces(*frame, *pixels, *maxSubdivisions, dt, *desiredTriangles, *aspectRatio, *height, *samples, *numRows)
}
