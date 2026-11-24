//go:build ignore

package main

import (
	"encoding/binary"
	"flag"
	"fmt"
	"math"
	"os"
	"runtime"
	"sync"
	"sync/atomic"
	"text/template"

	"github.com/Opioid/rgbe"
	"github.com/hunterloftis/pbr/pkg/geom"
	"github.com/rrothenb/fm-animations/utils"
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
}

func (s *SLR2) invisible(point geom.Vec) bool {
	cameraSpaceTransform := s.trans.Inverse()
	projectedPoint := cameraSpaceTransform.MultPoint(point)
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

func torusKnot(t, R, r float64, pInt, qInt int, path func(x float64) geom.Vec) geom.Vec {
	p := float64(pInt)
	q := float64(qInt)
	center := path(q * t).Scaled(R)
	delta := .01
	normal, _ := path(q*t + delta).Scaled(R).Minus(path(q*t - delta).Scaled(R)).Unit()
	sinVec, _ := normal.Cross(geom.Dir{0, 0, 1})
	cosVec, _ := normal.Cross(sinVec)
	return cosVec.Scaled(r * cos(p*t)).Plus(sinVec.Scaled(r * sin(p*t)).Plus(center))
}

func lissajousKnot(t float64, xN, yN, zN int) geom.Vec {
	return geom.Vec{sin(float64(xN) * t), sin(float64(yN) * t), cos(float64(zN) * t)}
}

func unitLissajousKnot(t float64, xN, yN, zN int) geom.Vec {
	point, _ := lissajousKnot(t, xN, yN, zN).Unit()
	return geom.Vec(point)
}

// The sleeve's centerline is a cable knot: a (p2, q2) torus knot wrapped
// around a (p1, q1) torus knot, as in series186, with all four counts and the
// radii set per frame by setKnot. torusKnot(t, R, r, p, q, path) goes q times
// along path and p times around it.
var (
	p1, q1, p2, q2 int
	// baseR and cableR are the two torus knots' tube radii, sleeveR the woven
	// sleeve's, all before objectScale, which sizes the whole thing so its
	// horizontal extent (1 + baseR + cableR + sleeveR) is objectExtent.
	baseR, cableR, sleeveR, objectScale float64
)

// objectExtent is the knot's horizontal half-width, a little beyond
// cameraPath's +-1.6 so the camera spends time both inside and outside it.
const objectExtent = 1.8

func baseKnot(x float64) geom.Vec {
	return torusKnot(x, 1, baseR, p1, q1, circle)
}

// cableKnot is the sleeve's centerline.
func cableKnot(x float64) geom.Vec {
	return torusKnot(x, 1, cableR, p2, q2, baseKnot).Scaled(objectScale)
}

// windingCount is a count in 2..7 from frequency f. acos(sin) is a triangle
// wave, so the counts come up about equally often over the series.
func windingCount(f, phase float64) int {
	return 2 + int(min(5, 6*math.Acos(sin(f*t+phase))/pi))
}

// coprimeWith is the count in 2..7 nearest q that is coprime with p (so not
// equal to it or a multiple of it), making the torus knot one closed strand.
func coprimeWith(p, q int) int {
	for d := 0; ; d++ {
		for _, c := range []int{q + d, q - d} {
			if c >= 2 && c <= 7 && gcd(p, c) == 1 {
				return c
			}
		}
	}
}

func gcd(a, b int) int {
	for b != 0 {
		a, b = b, a%b
	}
	return a
}

// weave is the woven sleeve on cableKnot: the (N, K) and (N, -K) cables woven
// plain, a 2-component link, in the plain layout so the sleeve can be far
// fatter than the knot's bends and pass through itself. N is picked per frame
// for about weaveCrossings crossings with square cells, so the weave's density
// on screen doesn't swing with the knot's length. Yarn .45 cell, flat .3, lift
// 1.1, crimp 3 as in the self-avoiding version; yarns now cut through each
// other wherever the sleeve does.
var weave *utils.CableWeave

const weaveCrossings = 3200

// setKnot sets the knot, sleeve and weave for time t. The sleeve is always
// more than cableR, so it swallows the base knot and collides with itself.
func setKnot() {
	p1 = windingCount(7, .4)
	q1 = coprimeWith(p1, windingCount(11, 1.3))
	p2 = windingCount(13, 2.2)
	q2 = coprimeWith(p2, windingCount(19, 3.1))
	baseR = .4 + .25*sin(47*t+.8)
	cableR = .25 + .15*sin(71*t+2.1)
	sleeveR = cableR * pow(2, 1+.75*sin(73*t+.5))
	objectScale = objectExtent / (1 + baseR + cableR + sleeveR)
	weave = utils.FitPlainCableWeave(cableKnot, sleeveR*objectScale, weaveCrossings, 3, .45, .3, 1.1, 20000)
	weave.Crimp = 3
	centerline = make([]geom.Vec, 4000)
	for i := range centerline {
		centerline[i] = cableKnot(index2radians(float64(i), len(centerline)))
	}
	fmt.Printf("knot: (%d,%d) on (%d,%d), radii %.3f %.3f, sleeve %.3f (scale %.3f), length %.2f\n",
		p2, q2, p1, q1, baseR, cableR, sleeveR, objectScale, weave.Length())
	fmt.Printf("weave: N %d, K %d, %d crossings, outer %.4f\n", weave.N, weave.K, 2*weave.N*weave.K, weave.Outer())
}

// numSurfaces is how many separate tubes uv2xyz describes (s = 0..numSurfaces-1).
const numSurfaces = 2

// outsideFOV is series186's fixed FOV; insideFOV is the FOV when the camera
// ends up inside the sleeve, where the knot surrounds it.
const outsideFOV, insideFOV = 30.0, 120.0

// centerline is cableKnot as a closed polyline, for distances to the sleeve.
var centerline []geom.Vec

// centerlineDistance is p's distance from cableKnot.
func centerlineDistance(p geom.Vec) float64 {
	best := math.Inf(1)
	for i, a := range centerline {
		b := centerline[(i+1)%len(centerline)]
		ab := b.Minus(a)
		x := max(0, min(1, p.Minus(a).Dot(ab)/ab.Dot(ab)))
		best = min(best, p.Minus(a.Plus(ab.Scaled(x))).Len())
	}
	return best
}

// background is the fraction of camera rays, over a grid across a fov-degree
// frame (fov along the larger axis, as Mitsuba's fov_axis="larger"), that miss
// the sleeve, treated as a solid tube of radius weave.Outer() around cableKnot.
func background(c *SLR2, fov float64) float64 {
	const n = 64
	tanX := tan(fov / 360 * pi)
	tanY := tanX / c.AspectRatio
	if c.AspectRatio < 1 {
		tanY = tanX
		tanX = tanY * c.AspectRatio
	}
	origin := c.position
	outer := weave.Outer()
	misses := 0
	for i := 0; i < n; i++ {
		for j := 0; j < n; j++ {
			x := (2*(float64(i)+.5)/n - 1) * tanX
			y := (2*(float64(j)+.5)/n - 1) * tanY
			// Camera space looks down -Z.
			dir, _ := c.trans.MultPoint(geom.Vec{x, y, -1}).Minus(origin).Unit()
			// Sphere-trace the tube.
			hit := false
			for d, steps := 0.0, 0; d < 10 && steps < 200; steps++ {
				step := centerlineDistance(origin.Plus(geom.Vec(dir).Scaled(d))) - outer
				if step < 1e-3 {
					hit = true
					break
				}
				d += step
			}
			if !hit {
				misses++
			}
		}
	}
	return float64(misses) / n / n
}

// cameraPath is series186's orbit: once around per series, rising and falling
// twice, at 3 to 7 (in 186's units) from the center while it's always looking.
// 186's knot reached about 3.5 out on average; this one is objectExtent, so the
// orbit is scaled to match, and like 186's it sometimes dips into the knot.
func cameraPath(t float64) geom.Vec {
	loc, _ := circle(t).Plus(geom.Vec{0, 0, .75 + 1*sin(2*t)}).Unit()
	return geom.Vec(loc).Scaled((5 + sin(t)*2) * objectExtent / 3.5)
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

// blendPattern is the blendbsdf weight (0..1) at p, a point on a yarn:
// series186's blendValue, evaluated in 186's units (base torus radius 1) by
// undoing objectScale, so its features are the same size relative to the knot.
func blendPattern(p geom.Vec) float64 {
	loc := p.Scaled(1 / objectScale)
	inner := texture186(pow(10, cos(79*t+.6)-1), loc.X, loc.Y, loc.Z)
	return shaper(texture186(1+.01*inner, loc.X, loc.Y, loc.Z), sin(83*t+1.9), 0)/2 + .5
}

// texture186 is series186's texture, with its strength.
func texture186(a, x, y, z float64) float64 {
	x = x * 2 * pi
	y = y * 2 * pi
	z = z * 2 * pi
	return sin(
		x + y +
			a*strength186(.1+2*t)*sin(x+a*strength186(.2+3*t)*sin(x)) +
			a*strength186(.3+5*t)*sin(y+a*strength186(.4+7*t)*sin(y)) +
			a*strength186(.5+5*t)*sin(z+a*strength186(.6+7*t)*sin(z)) +
			a*strength186(.7+11*t)*sin(2*x+3*y) +
			a*strength186(.8+13*t)*sin(2*y-3*z) +
			a*strength186(.9+17*t)*sin(3*z-5*x))
}

func strength186(x float64) float64 {
	return sin(x)*.75 + 1.25
}

// shaper is series186's: bounded [-1, 1], sharpness 10^a, exponent 10^b.
func shaper(x, a, b float64) float64 {
	return spow(pow(x/2+.5, pow(10, a))*2-1, pow(10, b))
}

// uv2xyz: the weave's two yarns, u around each yarn, v along it. u is the
// direction of the surface normal in the yarn's elliptical cross-section, not
// the ellipse's parametric angle (weave.Tube's u): the yarns are only Flat as
// thick as they are wide, so even parametric steps crowd the flat faces and
// leave the narrow edges with normals 1/Flat times further apart, which
// refraction shows as stripes. Even normal steps facet every part equally.
func uv2xyz(s int, u, v, t float64) geom.Vec {
	p, up, side, a, b := weave.Section(s, v)
	c, sn := cos(u), sin(u)
	k := 1 / sqrt(a*a*sn*sn+b*b*c*c)
	return p.Plus(up.Scaled(b * b * c * k)).Plus(side.Scaled(a * a * sn * k))
}

// ellipseAngle is the parametric angle (weave.Tube's u) of the point uv2xyz
// puts at normal angle u, unwrapped to follow u, so textures sampled with
// weave.Tube line up with the mesh.
func ellipseAngle(u float64) float64 {
	phi := math.Atan2(sin(u), weave.Flat*cos(u))
	return phi + 2*pi*math.Round((u-phi)/(2*pi))
}

// surfaceNormal is the outward normal of yarn s at (u, v). Mitsuba puts a
// shape's interior medium on the side away from its normals, so inward
// normals would fill the whole world with the medium.
func surfaceNormal(s int, u, v float64) geom.Dir {
	const du, dv = 1e-5, 1e-9
	around := uv2xyz(s, u+du, v, 0).Minus(uv2xyz(s, u-du, v, 0))
	along := uv2xyz(s, u, v+dv, 0).Minus(uv2xyz(s, u, v-dv, 0))
	normal, _ := around.Cross(along).Unit()
	return normal
}

// ringDensity tabulates, for each yarn, the cumulative "turning" along it at
// rings evenly spaced in v: how far the centerline's direction turns (radians)
// plus a floor of one radian per minRingSpacing of length, so straight stretches
// still get rings. Rings placed evenly in it turn the surface by equal angles,
// which puts them where the yarn bends to dive under its neighbour.
const minRingSpacing = 4 // weave cells
const maxSampleTurn = .1 // radians

func ringDensity() (table [numSurfaces][]float64, perimeter, length float64) {
	n := 2 * weave.N * weave.K * 32
	floor := 1 / (minRingSpacing * weave.Cell())
	for s := 0; s < numSurfaces; s++ {
		density := make([]float64, n)
		parallelFor(n, func(i int) {
			const h = 1e-8
			v := index2radians(float64(i), n)
			p0, _, _, _, _ := weave.Section(s, v)
			p1, _, _, _, _ := weave.Section(s, v+h)
			pm, _, _, _, _ := weave.Section(s, v-h)
			d1 := p1.Minus(pm).Scaled(1 / (2 * h))
			d2 := p1.Minus(p0.Scaled(2)).Plus(pm).Scaled(1 / (h * h))
			speed := d1.Len()
			// Where the plain weave folds over on the inside of a bend the yarn
			// has cusps; cap each sample's turning at maxSampleTurn so the
			// spikes there don't take most of the rings.
			density[i] = min(d1.Cross(d2).Len()/(speed*speed), maxSampleTurn*float64(n)/(2*pi)) + floor*speed
		})
		table[s] = make([]float64, n+1)
		for i := 0; i < n; i++ {
			table[s][i+1] = table[s][i] + density[i]*2*pi/float64(n)
		}
	}
	// Mean cross-section perimeter (Ramanujan) and yarn length, for texel shape.
	const samples = 10000
	for i := 0; i < samples; i++ {
		_, _, _, a, b := weave.Section(i%numSurfaces, 2*pi*math.Mod(float64(i)*math.Sqrt2, 1))
		perimeter += pi * (3*(a+b) - sqrt((3*a+b)*(a+3*b))) / samples
	}
	for s := 0; s < numSurfaces; s++ {
		length += weave.ThreadLength(s) / numSurfaces
	}
	return
}

// ringVs places nV+1 rings (v from 0 to 2pi) evenly in a ringDensity table.
func ringVs(table []float64, nV int) []float64 {
	n := len(table) - 1
	vs := make([]float64, nV+1)
	j := 0
	for r := 0; r <= nV; r++ {
		target := table[n] * float64(r) / float64(nV)
		for j < n-1 && table[j+1] < target {
			j++
		}
		x := (target - table[j]) / (table[j+1] - table[j])
		vs[r] = index2radians(float64(j)+math.Min(math.Max(x, 0), 1), n)
	}
	vs[nV] = 2 * pi
	return vs
}

// parallelFor runs body(i) for i in [0, n) across all cores, in chunks.
func parallelFor(n int, body func(i int)) {
	const chunk = 1024
	var next atomic.Int64
	var wg sync.WaitGroup
	for w := 0; w < runtime.NumCPU(); w++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for {
				start := int(next.Add(chunk)) - chunk
				if start >= n {
					return
				}
				end := start + chunk
				if end > n {
					end = n
				}
				for i := start; i < end; i++ {
					body(i)
				}
			}
		}()
	}
	wg.Wait()
}

func index2radians(index float64, n int) float64 {
	return index / float64(n) * pi * 2
}

func renderSurfaces(frame int, pixels int, maxSubdivisions int, dt float64, desiredTriangles int, aspectRatio float64, height int, samples int, numRows int) {
	frameNumber = frame
	width := int(aspectRatio * float64(height))
	t = float64(frameNumber) * dt
	setKnot()
	envSize := int(pow(float64(desiredTriangles), .5))
	cameraLoc := cameraPath(t)
	// Like 186, always looking at the center.
	focusPoint := geom.Vec{0, 0, 0}
	c := NewSLR2().MoveTo(cameraLoc).LookAt(focusPoint)
	c.AspectRatio = aspectRatio
	if centerlineDistance(cameraLoc) < weave.Outer() {
		// Inside the sleeve the knot surrounds the camera: a fixed wide FOV.
		c.FOV = insideFOV
		fmt.Printf("camera inside the sleeve, fov: %v\n", c.FOV)
	} else {
		c.FOV = outsideFOV
		fmt.Printf("camera outside the sleeve, fov: %v (background %.1f%%)\n", c.FOV, 100*background(c, c.FOV))
	}
	fmt.Printf("fov: %v\n", c.FOV)
	distance := cameraLoc.Minus(focusPoint).Len()
	fmt.Printf("\ncameraLoc: %v\nfocusPoint: %v\ndistance: %v\nt: %#v\n", cameraLoc, focusPoint, distance, t, c)
	// Size the mesh by angle, not quad shape: each step around a yarn (2pi/nU)
	// and each ring along it (the table's total/nV) turns the surface by the
	// same amount, so neither direction shows facets before the other.
	table, perimeter, length := ringDensity()
	turning := 0.0
	for s := 0; s < numSurfaces; s++ {
		turning += table[s][len(table[s])-1] / numSurfaces
	}
	nU := 16
	nV := int(turning / (2 * pi / float64(nU)))
	minZ := -1.0 // unused by the template
	if desiredTriangles > 0 {
		// nU*nV quads per surface, at 2 triangles each, over numSurfaces surfaces.
		quads := float64(desiredTriangles) / 2 / numSurfaces
		ratio := 2 * pi / turning
		nU = int(sqrt(quads * ratio))
		nV = int(sqrt(quads / ratio))
	}
	var vs [numSurfaces][]float64
	for s := 0; s < numSurfaces; s++ {
		vs[s] = ringVs(table[s], nV)
	}
	fmt.Printf("%.1f degrees per facet\n", 360/float64(nU))
	fmt.Printf("distance from center: %v, distance from focal point: %v, nU: %v, nV: %v\n", cameraLoc.Len(), distance, nU, nV)
	fmt.Printf("%.1f rings per weave crossing\n", float64(nV)/float64(2*weave.N*weave.K))
	if nU < 3 || nV < 3 {
		fmt.Printf("nU %v, nV %v: too few triangles to mesh the yarns\n", nU, nV)
		os.Exit(1)
	}
	// The textures are independent of the mesh: surface s owns the band of rows
	// [s, s+1]/numSurfaces, so its v texture coordinate is squeezed into it. The
	// preview (data/N.blend.rgbe) has its long side capped at JPEG's 65500 so
	// run.sh can convert it to view. The blend weight Mitsuba reads
	// (mitsuba.blend.pfm) is single-channel float with square-ish texels,
	// texelsPerTriangle per triangle of the mesh (1.35G, 5.4 GB, at 150M
	// triangles), so sharp contours in the pattern stay smooth.
	const texelsPerTriangle = 9
	const maxTexSize = 65500
	texCols := int(min(float64(nU), maxTexSize))
	texRows := int(min(float64(nV), maxTexSize/numSurfaces))
	fmt.Printf("textures: %v x %v\n", texCols, numSurfaces*texRows)
	texU := func(uIndex int) float32 { return float32(ellipseAngle(index2radians(float64(uIndex), nU)) / (2 * pi)) }
	texV := func(s, vIndex int) float32 { return float32((float64(s) + vs[s][vIndex]/(2*pi)) / numSurfaces) }
	// Every vertex, face and texel is independent: fill them in parallel into
	// buffers laid out in file order, then write each buffer in one go.
	// Vertex (s, uIndex, vIndex) is number (s*(nU+1)+uIndex)*(nV+1)+vIndex.
	vertexIndex := func(s, uIndex, vIndex int) int32 { return int32((s*(nU+1)+uIndex)*(nV+1) + vIndex) }
	const vertexSize = 8 * 4
	numVerticies := numSurfaces * (nU + 1) * (nV + 1)
	vertexData := make([]byte, numVerticies*vertexSize)
	parallelFor(numVerticies, func(i int) {
		s, uIndex, vIndex := i/((nU+1)*(nV+1)), i/(nV+1)%(nU+1), i%(nV+1)
		u, v := index2radians(float64(uIndex), nU), vs[s][vIndex]
		vertex := uv2xyz(s, u, v, t)
		normal := surfaceNormal(s, u, v)
		b := vertexData[i*vertexSize:]
		for k, x := range []float32{float32(vertex.X), float32(vertex.Y), float32(vertex.Z),
			float32(normal.X), float32(normal.Y), float32(normal.Z), texU(uIndex), texV(s, vIndex)} {
			binary.LittleEndian.PutUint32(b[4*k:], math.Float32bits(x))
		}
	})
	// Two triangles per quad, quads in (s, vIndex, uIndex) order.
	const faceSize = 1 + 3*4
	numFaces := numSurfaces * nV * nU * 2
	faceData := make([]byte, numFaces*faceSize)
	parallelFor(numFaces/2, func(i int) {
		s, vIndex, uIndex := i/(nV*nU), i/nU%nV, i%nU
		topRight := vertexIndex(s, uIndex, vIndex)
		topLeft := vertexIndex(s, uIndex+1, vIndex)
		botRight := vertexIndex(s, uIndex, vIndex+1)
		botLeft := vertexIndex(s, uIndex+1, vIndex+1)
		// Wound so the face normals point out of the yarn.
		for k, tri := range [2][3]int32{{topRight, topLeft, botLeft}, {topRight, botLeft, botRight}} {
			b := faceData[(2*i+k)*faceSize:]
			b[0] = 3
			for j, index := range tri {
				binary.LittleEndian.PutUint32(b[1+4*j:], uint32(index))
			}
		}
	})
	plyDataPath := fmt.Sprintf("data/%v.data.ply", frameNumber)
	plyData, _ := os.Create(plyDataPath)
	plyData.Write(vertexData)
	plyData.Write(faceData)
	plyData.Close()
	envmapArray := []float32{}
	// Gray: rgbe always has 3 channels; Mitsuba reads equal ones as that value.
	blendArray := make([]float32, numSurfaces*texRows*texCols*3)
	parallelFor(numSurfaces*texRows*texCols, func(i int) {
		s, row, col := i/(texRows*texCols), i/texCols%texRows, i%texCols
		// Sample the 3D textures at the texel's center on the yarn.
		u := index2radians(float64(col)+.5, texCols)
		v := index2radians(float64(row)+.5, texRows)
		blendValue := float32(blendPattern(weave.Tube(s, u, v)))
		for k := 0; k < 3; k++ {
			blendArray[3*i+k] = blendValue
		}
	})
	// Square texels: columns over the cross-section's perimeter, rows over the
	// yarn's length.
	texels := float64(texelsPerTriangle * numFaces / numSurfaces)
	blendCols := int(sqrt(texels * perimeter / length))
	blendRows := int(texels / float64(blendCols))
	fmt.Printf("blend: %v x %v\n", blendCols, numSurfaces*blendRows)
	// PFM rows run bottom to top (Mitsuba flips them back on reading), so file
	// row j is texture row numSurfaces*blendRows-1-j.
	// Each texel is the pattern's average over the texel, not its value at the
	// center: a near-step pattern then stores how much of the texel is on each
	// side, and bilinear filtering puts the contour between texels instead of
	// along their edges. 2x2 samples first; if they differ by a jump rather than
	// a gentle slope (whose 2x2 average is already accurate) the texel holds an
	// edge and gets blendSupersample^2 samples.
	const blendSupersample = 4
	blendData := make([]byte, numSurfaces*blendRows*blendCols*4)
	parallelFor(numSurfaces*blendRows*blendCols, func(i int) {
		s, row, col := i/(blendRows*blendCols), i/blendCols%blendRows, i%blendCols
		average := func(n int) (mean, spread float64) {
			lo, hi := math.Inf(1), math.Inf(-1)
			for a := 0; a < n; a++ {
				for b := 0; b < n; b++ {
					u := index2radians(float64(col)+(float64(a)+.5)/float64(n), blendCols)
					v := index2radians(float64(row)+(float64(b)+.5)/float64(n), blendRows)
					value := blendPattern(weave.Tube(s, u, v))
					mean += value
					lo, hi = math.Min(lo, value), math.Max(hi, value)
				}
			}
			return mean / float64(n*n), hi - lo
		}
		value, spread := average(2)
		if spread > .25 {
			value, _ = average(blendSupersample)
		}
		j := (numSurfaces*blendRows-1-(s*blendRows+row))*blendCols + col
		binary.LittleEndian.PutUint32(blendData[4*j:], math.Float32bits(float32(value)))
	})
	for vIndex := 0; vIndex < envSize; vIndex++ {
		for uIndex := 0; uIndex < envSize; uIndex++ {
			u := float64(uIndex) / float64(envSize) * 2 * pi
			v := float64(vIndex) / float64(envSize) * pi
			power := 2 * pow(10, sin(5*t)/2+.5)
			envmapValue := float32(pow(sin(u/2), power) * pow(sin(v), power))
			envmapArray = append(envmapArray, envmapValue, envmapValue, envmapValue)
		}
	}

	fmt.Println("Mitsuba!")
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
	plyHeader, _ := os.Create(plyHeaderPath)
	mesh := MeshType{}
	mesh.NumVertices = numVerticies
	mesh.NumFaces = numFaces
	tmpl.Execute(plyHeader, mesh)
	envmap, _ := os.Create(envPath)
	rgbe.Encode(envmap, envSize, envSize, envmapArray)
	blend, _ := os.Create(blendPath)
	rgbe.Encode(blend, texCols, numSurfaces*texRows, blendArray)
	blendFile, _ := os.Create("mitsuba.blend.pfm")
	fmt.Fprintf(blendFile, "Pf\n%d %d\n-1.0\n", blendCols, numSurfaces*blendRows)
	blendFile.Write(blendData)
	blendFile.Close()
	sensorFile, _ := os.Create("sensor.xml")

	type sensor struct {
		Camera        geom.Vec
		LookAt        geom.Vec
		Distance      float64
		MinZ          float64
		FOV           float64
		Aperture      float64
		Height        int
		Width         int
		Samples       int
		RowHeight     int
		Scale         float64
		G             float64
		Red           float64
		Green         float64
		Blue          float64
		Red2          float64
		Green2        float64
		Blue2         float64
		EnvX          float64
		EnvY          float64
		EnvZ          float64
		IntIOR        float64
		ExtIOR        float64
		FilmIOR       float64
		FilmThickness float64
		Abbe          float64
		Albedo        float64
		SigmaT        float64
	}
	sensorTemplate, _ := template.New("some template").Parse(`
<scene version="2.0.0">
    <sensor type="perspective" id="Camera-camera">
        <string name="fov_axis" value="larger"/>
        <float name="fov" value="{{ .FOV }}"/>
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
   <shape type="ply">
        <string name="filename" value="mitsuba.ply"/>
		<bsdf type="blendbsdf">
			<texture type="bitmap" name="weight">
				<string name="filename" value="mitsuba.blend.pfm"/>
				<boolean name="raw" value="true"/>
			</texture>
			<bsdf type="thindielectric">
				<float name="film_thickness" value="{{ .FilmThickness }}"/>
				<float name="film_ior" value="{{ .FilmIOR }}"/>
				<float name="int_ior" value="{{ .IntIOR }}"/>
				<float name="ext_ior" value="{{ .ExtIOR }}"/>
				<float name="abbe" value="{{ .Abbe }}"/>
			</bsdf>
			<bsdf type="thindielectric">
				<float name="int_ior" value="{{ .IntIOR }}"/>
				<float name="ext_ior" value="{{ .ExtIOR }}"/>
				<float name="abbe" value="{{ .Abbe }}"/>
			</bsdf>
		</bsdf>
        <ref id="medium1" name="interior"/>
    </shape>
</scene>
`)

	// Material as series186: a blend of a thin-film thindielectric and a plain
	// one, with an index barely above 1 (1.0001 to 1.01, geometrically around
	// 1.001), swapped inside/outside on odd frames.
	intIor := 1 + pow(10, cos(23*t+.3)-3)
	extIor := 1.0
	if frameNumber%2 == 1 {
		extIor = intIor
		intIor = 1.0
	}
	// The film's optical thickness n*d sweeps 100-750 nm, the vivid orders; its
	// index is picked for the look, and d follows.
	opticalThickness := 100 + (sin(67*t+5.4)/2+.5)*650
	filmIor := 1.8 + sin(31*t+1.2)*.7
	filmThickness := opticalThickness / filmIor
	// Dispersion strength (delta n) from subtle to flint-like fire; the Abbe
	// number follows from it and the index.
	dispStrength := .005 + (sin(37*t+3.6)/2+.5)*.020
	abbe := (max(intIor, extIor) - 1) / dispStrength
	// Medium: albedo 0 to 1, sigma_t 1e-8 to 1, g from back- to forward-scattering.
	albedo := sin(53*t+6)/2 + .5
	sigmaT := pow(10, sin(59*t+.9)*4-4)
	g := cos(61*t+3.1) * .95
	fmt.Printf("albedo: %v, sigma_t: %v, g: %v\n", albedo, sigmaT, g)
	fmt.Printf("int_ior: %v, ext_ior: %v, film_ior: %v, film: %v nm (optical %v), dispersion: %v, abbe: %v\n",
		intIor, extIor, filmIor, filmThickness, opticalThickness, dispStrength, abbe)

	sensorTemplate.Execute(sensorFile, sensor{
		cameraLoc,
		focusPoint,
		distance,
		minZ,
		c.FOV,
		0, // pinhole: no aperture
		height,
		width,
		samples,
		height / numRows,
		pow(10, sin(17*t)+2),
		g,
		cos(2*t)/3 + .666,
		sin(3*t)/3 + .666,
		sin(5*t)/3 + .666,
		.666 - cos(2*t)/3,
		.666 - sin(3*t)/3,
		.666 - sin(5*t)/3,
		// Envmap rotations as series186: each axis swept +-179 degrees.
		sin(89*t+.2) * 179,
		sin(97*t+1.7) * 179,
		sin(101*t+2.9) * 179,
		intIor,
		extIor,
		filmIor,
		filmThickness,
		abbe,
		albedo,
		sigmaT,
	})
}

func main() {
	frame := flag.Int("frame", 0, "Specify frame")
	pixels := flag.Int("pixels", 256, "Specify height and width of generated image")
	maxSubdivisions := flag.Int("maxsubdivisions", 1000, "Max subdivisions")
	maxFrames := flag.Int("maxframes", 256, "Max frames")
	desiredTriangles := flag.Int("desiredtriangles", 0, "The desired number of triangles to render")
	aspectRatio := flag.Float64("aspectratio", 1.0, "Aspect ratio")
	height := flag.Int("height", 4096, "Height")
	samples := flag.Int("samples", 1024, "Samples")
	numRows := flag.Int("numrows", 1, "Number rows")
	flag.Parse()
	fmt.Printf("frame: %v, pixels: %v, maxSubdivisions: %v, maxFrames: %v\n", *frame, *pixels, *maxSubdivisions, *maxFrames)
	dt := pi * 2 / float64(*maxFrames)
	renderSurfaces(*frame, *pixels, *maxSubdivisions, dt, *desiredTriangles, *aspectRatio, *height, *samples, *numRows)
}
