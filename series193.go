//go:build ignore

// series193: etched-glass lattice. 161's carved tunnel lattice (camera in the
// empty wedge looking at the centre cell) of near-realistic dispersive glass,
// coloured by 161's inverted-ramp envmap with an animated per-channel gamma
// and a low-index thin film hue-matched to it (angle-dependent hue drift),
// plus:
//   - shapes from mild star (a=-.3) through sphere (a=0) to cube (a≈.62) via
//     161's cube() surface; ~10% of frames pass a=.5, where it starts to fold
//   - an assortment of symmetric lattice offsets (frame % 5)
//   - an assortment of symmetric 45°-multiple rotation patterns (frame % 7)
//   - a small per-cell position/rotation "error" scaled by FM envelopes that are
//     exactly 0 at frame 0 and frame maxFrames/2
//   - a homogeneous interior medium from effectively clear to milky, never opaque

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
)

var primes = []int{2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83, 89, 97, 101, 103, 107, 109, 113, 127, 131, 137, 139, 149, 151, 157, 163, 167, 173, 179, 181, 191, 193, 197, 199, 211, 223, 227, 229, 233, 239, 241, 251, 257, 263, 269, 271}

func prime(i int) float64 {
	return float64(primes[i-1])
}

var sin = math.Sin
var cos = math.Cos
var pow = math.Pow
var sqrt = math.Sqrt
var pi = math.Pi
var abs = math.Abs

// unit maps a sine-like value in [-1,1] to [0,1].
func unit(x float64) float64 {
	return x/2 + .5
}

// shapeA is the cube() deformation: 0 is a sphere, a<0 a concave 6-pointed
// star (spikes on the axes), a>0 a convex cube. Past .5 the angle warps lose
// monotonicity and the surface folds into itself (wanted on a few frames).
var shapeA float64

// cube is 161's surface: a sphere pushed toward a star (a<0) or cube (a>0).
func cube(u, v float64) geom.Vec {
	a := shapeA
	return geom.Vec{
		sin(v/2.0+a*sin(v)) * cos(u-a*sin(2*u)),
		sin(v/2.0+a*sin(v)) * sin(u+a*sin(2*u)),
		cos(v/2.0 - a*sin(v)),
	}
}

func index2radians(index float64, n int) float64 {
	return index / float64(n) * pi * 2
}

// outward unit normal by central differences (as 161), with a pole fallback
// and an orientation check so it always points away from the centre.
func normalAt(uIndex, vIndex, nU, nV int) geom.Vec {
	u := index2radians(float64(uIndex), nU)
	v := index2radians(float64(vIndex), nV)
	left := cube(index2radians(float64(uIndex)-.1, nU), v)
	right := cube(index2radians(float64(uIndex)+.1, nU), v)
	up := cube(u, index2radians(float64(vIndex)+.1, nV))
	down := cube(u, index2radians(float64(vIndex)-.1, nV))
	n := left.Minus(right).Cross(up.Minus(down))
	p := cube(u, v)
	if n.Len() < 1e-12 {
		n = p
	}
	if n.Dot(p) < 0 {
		n = n.Scaled(-1)
	}
	return n.Scaled(1 / n.Len())
}

// cellRand is a fixed pseudo-random value in [-1,1] per lattice cell and
// channel k, so the error pattern is stable and only its amplitude animates.
func cellRand(x, y, z, k int) float64 {
	s := sin(float64(x)*12.9898+float64(y)*78.233+float64(z)*37.719+float64(k)*4.581) * 43758.5453
	return (s-math.Floor(s))*2 - 1
}

func rotX(p geom.Vec, deg float64) geom.Vec {
	r := deg * pi / 180
	return geom.Vec{p.X, p.Y*cos(r) - p.Z*sin(r), p.Y*sin(r) + p.Z*cos(r)}
}
func rotY(p geom.Vec, deg float64) geom.Vec {
	r := deg * pi / 180
	return geom.Vec{p.X*cos(r) + p.Z*sin(r), p.Y, -p.X*sin(r) + p.Z*cos(r)}
}
func rotZ(p geom.Vec, deg float64) geom.Vec {
	r := deg * pi / 180
	return geom.Vec{p.X*cos(r) - p.Y*sin(r), p.X*sin(r) + p.Y*cos(r), p.Z}
}

// rotation applies x, then y, then z, matching the order in the scene XML.
func rotation(p, r geom.Vec) geom.Vec {
	return rotZ(rotY(rotX(p, r.X), r.Y), r.Z)
}

func iabs(i int) int {
	if i < 0 {
		return -i
	}
	return i
}

// offsetLoc places cell (x,y,z) for one of the symmetric offset patterns.
// Every pattern keeps distinct cells at least 1 apart along some axis, so
// shapes scaled to fit a unit cell never overlap.
func offsetLoc(mode, x, y, z, num int, funnel float64) geom.Vec {
	fx, fy, fz := float64(x), float64(y), float64(z)
	switch mode {
	case 1: // body-centred: odd depth layers shifted half a cell in y and z
		if iabs(x)%2 == 1 {
			fy += .5
			fz += .5
		}
	case 2: // brick: odd-|z| rows shifted half a cell in y
		if iabs(z)%2 == 1 {
			fy += .5
		}
	case 3: // checkerboard in depth: odd |y|+|z| cells pushed half a cell along x
		if (iabs(y)+iabs(z))%2 == 1 {
			fx += .5
		}
	case 4: // funnel: the cross-section spreads with depth (spacing stays >= 1)
		s := 1 + funnel*(fx+float64(num))
		fy *= s
		fz *= s
	}
	return geom.Vec{fx, fy, fz}
}

// skipShifted drops the extra end cell that a half-cell shift would add, so
// shifted rows stay mirror-symmetric about 0.
func skipShifted(mode, x, y, z, num int) bool {
	switch mode {
	case 1:
		return iabs(x)%2 == 1 && (y == num || z == num)
	case 2:
		return iabs(z)%2 == 1 && y == num
	case 3:
		return (iabs(y)+iabs(z))%2 == 1 && x == num
	}
	return false
}

// rotationPattern gives the base rotation (degrees about x, y, z, all
// multiples of 45) of cell (x,y,z) for one of the symmetric patterns.
func rotationPattern(mode, x, y, z int) geom.Vec {
	ax, ay, az := iabs(x), iabs(y), iabs(z)
	p := (ax + ay + az) % 2
	switch mode {
	case 1: // all turned 45° about the view axis: diamonds
		return geom.Vec{45, 0, 0}
	case 2: // all turned 45° about z
		return geom.Vec{0, 0, 45}
	case 3: // checkerboard: odd cells turned 45° about the view axis
		return geom.Vec{45 * float64(p), 0, 0}
	case 4: // checkerboard: even cells 90° about y (poles swap), odd 45° about x
		if p == 0 {
			return geom.Vec{0, 90, 0}
		}
		return geom.Vec{45, 0, 0}
	case 5: // each axis turned 45° on odd rows along that axis
		return geom.Vec{45 * float64(ax%2), 45 * float64(ay%2), 45 * float64(az%2)}
	case 6: // twisting tunnel: 0/45/90/135° about the view axis by depth
		return geom.Vec{45 * float64(ax%4), 0, 0}
	}
	return geom.Vec{0, 0, 0}
}

// cubeRotationPattern is used on cube-ish frames. A cube with a face square
// to the camera is a window: rays pass its parallel faces undeflected and the
// env shows straight through the stack. With an edge toward the camera (45°
// about y or z, never about the view axis x) rays meet a 90° prism and TIR.
// Every pattern turns the centre cell edge-on.
func cubeRotationPattern(mode, x, y, z int) geom.Vec {
	ay, az := iabs(y), iabs(z)
	p := (iabs(x) + ay + az) % 2
	switch mode {
	case 1: // all edge-on about y
		return geom.Vec{0, 45, 0}
	case 2: // checkerboard: even about z, odd about y
		if p == 0 {
			return geom.Vec{0, 0, 45}
		}
		return geom.Vec{0, 45, 0}
	case 3: // only the cells around the view axis turned; the rest stay
		// square (and, with per-instance scale, full size)
		if ay <= 1 && az <= 1 {
			return geom.Vec{0, 0, 45}
		}
		return geom.Vec{0, 0, 0}
	}
	return geom.Vec{0, 0, 45} // all edge-on about z
}

const cubeRotationModes = 4

// cubeish is where the faces are flat enough to act as windows.
const cubeish = .2

// ---- Thin-film hue matching (from series192) ----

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
// the ambient → film → glass stack (Airy formula, as in the mitsuba fork,
// whose ambient is ext_ior), for a film of optical thickness n_f·d.
func filmReflectance(l, optical, ambientIor, filmIor, substrateIor float64) float64 {
	r01 := (ambientIor - filmIor) / (ambientIor + filmIor)
	r12 := (filmIor - substrateIor) / (filmIor + substrateIor)
	cp := cos(4 * pi * optical / l)
	return (r01*r01 + r12*r12 + 2*r01*r12*cp) / (1 + r01*r01*r12*r12 + 2*r01*r12*cp)
}

// filmRGB is the linear sRGB colour of the film's reflectance under an
// equal-energy white, white-balanced so a flat reflectance is neutral.
func filmRGB(optical, ambientIor, filmIor, substrateIor float64) [3]float64 {
	var X, Y, Z, Xw, Yw, Zw float64
	for l := 380.0; l <= 780; l += 2 {
		x, y, z := cie1931(l)
		R := filmReflectance(l, optical, ambientIor, filmIor, substrateIor)
		X, Y, Z = X+R*x, Y+R*y, Z+R*z
		Xw, Yw, Zw = Xw+x, Yw+y, Zw+z
	}
	c, w := xyzToLinearSRGB(X, Y, Z), xyzToLinearSRGB(Xw, Yw, Zw)
	return [3]float64{c[0] / w[0], c[1] / w[1], c[2] / w[2]}
}

// hueChroma is the HSV hue in [0, 1) and chroma (max − min) of c.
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

// matchFilm returns the optical thickness (nm, 80-1400) whose normal-incidence
// film colour has hue closest to target, ignoring thicknesses whose colour is
// under .35 of the most vivid one (weak, unstable hue). Among those within 1°
// of the best match it takes the one nearest preferred, so the frame's sweep
// still picks the interference order. It also returns the hue miss in degrees.
func matchFilm(target, preferred, ambientIor, filmIor, substrateIor float64) (float64, float64) {
	type cand struct{ o, h, ch float64 }
	cands := []cand{}
	maxChroma := 0.0
	for o := 80.0; o <= 1400; o++ {
		h, ch := hueChroma(filmRGB(o, ambientIor, filmIor, substrateIor))
		cands = append(cands, cand{o, h, ch})
		maxChroma = math.Max(maxChroma, ch)
	}
	dist := make([]float64, len(cands))
	bestD := 2.0
	for i, c := range cands {
		dist[i] = 2
		if c.ch < .35*maxChroma {
			continue
		}
		d := abs(c.h - target)
		if d > .5 {
			d = 1 - d
		}
		dist[i] = d
		bestD = math.Min(bestD, d)
	}
	best := -1
	for i, c := range cands {
		if dist[i] <= bestD+1.0/360 && (best < 0 || abs(c.o-preferred) < abs(cands[best].o-preferred)) {
			best = i
		}
	}
	return cands[best].o, bestD * 360
}

const offsetModes = 5
const rotationModes = 7

func writeDummy(path string) {
	f, _ := os.Create(path)
	rgbe.Encode(f, 1, 1, []float32{0, 0, 0})
	f.Close()
}

func renderSurfaces(frameNumber int, dt float64, desiredTriangles int, aspectRatio float64, height int, samples int) {
	width := int(math.Round(aspectRatio * float64(height)))
	t := float64(frameNumber) * dt

	// ---- per-frame parameters ----
	// a from -.3 (mild star; stronger stars left the frame mostly empty,
	// showing the env through the gaps) up to ~.62. A sinh of the sine, unlike
	// the plain sine, doesn't dwell at the extremes; the range is set so that
	// exactly 10% of the time a > .5, where the surface folds.
	const shapeB = 6.0
	sinhS := math.Sinh(shapeB*sin(.4*pi)) / math.Sinh(shapeB) // value at the 90th percentile
	shapeHalf := .8 / (1 + sinhS)
	shapeA = -.3 + shapeHalf + shapeHalf*math.Sinh(shapeB*sin(prime(6)*t+.9))/math.Sinh(shapeB)
	cameraLoc := geom.Vec{-1 + .1*sin(prime(1)*t), 0, 0}
	focusPoint := geom.Vec{0, 0, 0}
	fov := 127.5 + 7.5*sin(prime(2)*t+2.2) // horizontal, 120-135° (161 used 135)

	// near-realistic glass, slightly extended; Abbe favours the high
	// (low-dispersion) end
	intIor := 1.65 + .27*sin(prime(7)*t+.4)
	// surrounding medium: the relative index int/ext sweeps from glass in air
	// (int/1.00028) down to .95, where the shapes are slightly LESS dense than
	// their surroundings and act like faint bubbles: near-invisible face-on,
	// total internal reflection at grazing angles (161-343 was .971). A sine
	// sweep dwells at both ends and passes quickly through 1 (invisible).
	relIor := .95 + (intIor/1.00028-.95)*unit(sin(prime(20)*t+1.9))
	extIor := intIor / relIor
	abbe := 20 + 75*sqrt(unit(sin(prime(8)*t+1.1)))

	// medium: optical depth across one shape 1e-4 (clear) to ~.3 (milky)
	opticalDepth := pow(10, -4+3.5*unit(sin(prime(11)*t+1.7)))
	albedo := .5 + .5*unit(sin(prime(12)*t+.6))
	g := .9 * sin(prime(13)*t+2.4)

	// coloured envmap: 161's inverted ramp (dark spot down the tunnel) with a
	// per-channel gamma 1/2..2; 161's fixed blue was (1/2, 1, 2)
	envPower := .5 * pow(2, sin(prime(14)*t+.8))
	envExp := [3]float64{
		pow(2, sin(prime(9)*t+2.7)),
		pow(2, sin(prime(10)*t+.3)),
		pow(2, sin(prime(15)*t+1.3)),
	}

	// thin film, hue-matched to the envmap so it adds only an angle-dependent
	// hue drift: the env's mean colour per channel is mean(1-e^k) = k/(k+1).
	// The film index sits BETWEEN the surrounding medium and the glass (20-80%
	// of the way), like an AR coating: reflectance stays low so the glass
	// doesn't go milky. Below both, the fork's film model (which ignores
	// frustrated TIR) totally reflects before the bare interface would, which
	// turned the bubble frames' edges into thick black bands.
	envHue, _ := hueChroma([3]float64{envExp[0] / (envExp[0] + 1), envExp[1] / (envExp[1] + 1), envExp[2] / (envExp[2] + 1)})
	filmIor := extIor + (intIor-extIor)*(.2+.6*unit(sin(prime(18)*t+2.1)))
	preferredOptical := 100 + 650*unit(sin(prime(19)*t+.7)) // picks the interference order
	optical, hueMiss := matchFilm(envHue, preferredOptical, extIor, filmIor, intIor)
	filmThickness := optical / filmIor // physical nm, as the fork expects

	// ---- arrangement ----
	offsetMode := frameNumber % offsetModes
	rotationMode := frameNumber % rotationModes
	pattern := rotationPattern
	if shapeA > cubeish {
		rotationMode = frameNumber % cubeRotationModes
		pattern = cubeRotationPattern
	}
	funnel := .02 + .02*unit(sin(prime(16)*t+.5))

	// FM error envelopes: integer frequencies, so both are exactly 0 at t=0
	// and t=pi (frame maxFrames/2). Amplitudes stay small: subtle shifts only.
	posEnv := sin(prime(3)*t + 1.5*sin(prime(5)*t))
	rotEnv := sin(prime(4)*t + 2*sin(prime(17)*t))
	posErr := .01 * posEnv // cell units
	rotErr := 1.5 * rotEnv // degrees

	fmt.Printf("t: %v, a: %v, camera: %v, fov: %v\n", t, shapeA, cameraLoc, fov)
	fmt.Printf("int_ior: %v, ext_ior: %v (relative %.4f), abbe: %v, film_ior: %v, film_thickness: %v nm (optical %v, env hue %.1f°, miss %.1f°)\n", intIor, extIor, relIor, abbe, filmIor, filmThickness, optical, envHue*360, hueMiss)
	fmt.Printf("optical depth/shape: %v, albedo: %v, g: %v, env power: %v, env channel exps: %v\n", opticalDepth, albedo, g, envPower, envExp)
	fmt.Printf("offset mode: %v, rotation mode: %v (cube set: %v), funnel: %v, pos err: %v, rot err: %v°\n", offsetMode, rotationMode, shapeA > cubeish, funnel, posErr, rotErr)

	// ---- lattice ----
	type instance struct {
		Loc   geom.Vec
		Rot   geom.Vec
		Base  geom.Vec // the pattern rotation, before the error
		Scale float64
	}
	num := 18 // as 161's Jan-2024 batch code (59d5647)
	instances := []instance{}
	for y := -num; y <= num; y++ {
		for x := -num; x <= num; x++ {
			for z := -num; z <= num; z++ {
				if skipShifted(offsetMode, x, y, z, num) {
					continue
				}
				loc := offsetLoc(offsetMode, x, y, z, num, funnel)
				// 161's carve: drop the wedges along ±x so the camera sits
				// in an empty pyramid looking down the far one
				if abs(loc.X) > abs(loc.Y) && abs(loc.X) > abs(loc.Z) {
					continue
				}
				if loc.Minus(cameraLoc).Len() < .75 {
					continue
				}
				loc = loc.Plus(geom.Vec{cellRand(x, y, z, 0), cellRand(x, y, z, 1), cellRand(x, y, z, 2)}.Scaled(posErr))
				base := pattern(rotationMode, x, y, z)
				rot := base.Plus(geom.Vec{cellRand(x, y, z, 3), cellRand(x, y, z, 4), cellRand(x, y, z, 5)}.Scaled(rotErr))
				instances = append(instances, instance{loc, rot, base, 0})
			}
		}
	}

	// per-instance scale: each shape is sized so that, at its own pattern
	// rotation (plus the worst-case rotation error), it fits inside its cell
	// with half-extent .49 (as 161) including the position error. Every
	// shape stays inside its own cell, so neighbours can't overlap, and
	// unrotated shapes aren't shrunk to fit the widest rotated one.
	const ns = 160
	errCorner := abs(rotErr)
	extentOf := map[geom.Vec]float64{}
	for _, in := range instances {
		if _, ok := extentOf[in.Base]; ok {
			continue
		}
		ext := 0.0
		for _, e := range [][3]float64{{0, 0, 0}, {1, 1, 1}, {-1, 1, -1}, {1, -1, -1}, {-1, -1, 1}} {
			rr := in.Base.Plus(geom.Vec{e[0], e[1], e[2]}.Scaled(errCorner))
			for i := 0; i <= ns; i++ {
				for j := 0; j <= ns; j++ {
					p := rotation(cube(index2radians(float64(i), ns), index2radians(float64(j), ns)), rr)
					ext = math.Max(ext, math.Max(abs(p.X), math.Max(abs(p.Y), abs(p.Z))))
				}
			}
		}
		extentOf[in.Base] = ext
	}
	scale := 0.0 // the largest, for the medium and the log
	for i := range instances {
		instances[i].Scale = (.49 - abs(posErr)) / extentOf[instances[i].Base]
		scale = math.Max(scale, instances[i].Scale)
	}
	// medium thickness in world units ~ the shape's diameter (the medium is
	// shared, so use the unrotated-or-largest shape)
	sigmaT := opticalDepth / (2 * (.49 - abs(posErr)))
	fmt.Printf("instances: %v, scale: %v, sigma_t: %v\n", len(instances), scale, sigmaT)

	// ---- mesh ----
	n := int(sqrt(float64(desiredTriangles) / 2))
	if n < 64 {
		n = 64
	}
	nU, nV := n, n
	// face winding chosen so geometric normals point outward
	a0 := cube(index2radians(float64(nU/8), nU), index2radians(float64(nV/2), nV))
	a1 := cube(index2radians(float64(nU/8+1), nU), index2radians(float64(nV/2+1), nV))
	a2 := cube(index2radians(float64(nU/8+1), nU), index2radians(float64(nV/2), nV))
	flip := a1.Minus(a0).Cross(a2.Minus(a0)).Dot(a0) < 0

	plyData, _ := os.Create(fmt.Sprintf("data/%v.data.ply", frameNumber))
	w := bufio.NewWriterSize(plyData, 1<<24)
	// vertices, rows computed in parallel and written in order
	rowBytes := (nV + 1) * 24
	workers := runtime.NumCPU()
	chunk := workers * 4
	bufs := make([][]byte, chunk)
	for i := range bufs {
		bufs[i] = make([]byte, rowBytes)
	}
	for u0 := 0; u0 <= nU; u0 += chunk {
		var wg sync.WaitGroup
		rows := chunk
		if u0+rows > nU+1 {
			rows = nU + 1 - u0
		}
		for r := 0; r < rows; r++ {
			wg.Add(1)
			go func(r int) {
				defer wg.Done()
				uIndex := u0 + r
				b := bufs[r]
				for vIndex := 0; vIndex <= nV; vIndex++ {
					p := cube(index2radians(float64(uIndex), nU), index2radians(float64(vIndex), nV))
					nn := normalAt(uIndex, vIndex, nU, nV)
					o := vIndex * 24
					for k, f := range [6]float64{p.X, p.Y, p.Z, nn.X, nn.Y, nn.Z} {
						binary.LittleEndian.PutUint32(b[o+4*k:], math.Float32bits(float32(f)))
					}
				}
			}(r)
		}
		wg.Wait()
		for r := 0; r < rows; r++ {
			w.Write(bufs[r])
		}
	}
	idx := func(u, v int) uint32 { return uint32(u*(nV+1) + v) }
	var face [13]byte
	face[0] = 3
	writeTri := func(a, b, c uint32) {
		if flip {
			b, c = c, b
		}
		binary.LittleEndian.PutUint32(face[1:], a)
		binary.LittleEndian.PutUint32(face[5:], b)
		binary.LittleEndian.PutUint32(face[9:], c)
		w.Write(face[:])
	}
	numFaces := 0
	for vIndex := 0; vIndex < nV; vIndex++ {
		for uIndex := 0; uIndex < nU; uIndex++ {
			topRight := idx(uIndex, vIndex)
			topLeft := idx(uIndex+1, vIndex)
			botRight := idx(uIndex, vIndex+1)
			botLeft := idx(uIndex+1, vIndex+1)
			writeTri(topRight, botLeft, topLeft)
			writeTri(topRight, botRight, botLeft)
			numFaces += 2
		}
	}
	w.Flush()
	plyData.Close()

	header, _ := os.Create(fmt.Sprintf("data/%v.header.ply", frameNumber))
	fmt.Fprintf(header, `ply
format binary_little_endian 1.0
element vertex %d
property float32 x
property float32 y
property float32 z
property float32 nx
property float32 ny
property float32 nz
element face %d
property list uint8 int32 vertex_index
end_header
`, (nU+1)*(nV+1), numFaces)
	header.Close()

	// ---- envmap (grey) ----
	envSize := 2048
	envmapArray := make([]float32, 0, envSize*envSize*3)
	for vIndex := 0; vIndex < envSize; vIndex++ {
		for uIndex := 0; uIndex < envSize; uIndex++ {
			u := float64(uIndex) / float64(envSize) * 2 * pi
			v := float64(vIndex) / float64(envSize) * 2 * pi
			e := pow(sin(u/2), envPower*4) * pow(abs(sin(v/2)), envPower)
			envmapArray = append(envmapArray,
				float32(1-pow(e, envExp[0])),
				float32(1-pow(e, envExp[1])),
				float32(1-pow(e, envExp[2])))
		}
	}
	envmap, _ := os.Create(fmt.Sprintf("data/%v.rgbe", frameNumber))
	rgbe.Encode(envmap, envSize, envSize, envmapArray)
	envmap.Close()
	// run.sh moves/converts these; this series doesn't use them
	writeDummy(fmt.Sprintf("data/%v.blend.rgbe", frameNumber))
	writeDummy(fmt.Sprintf("data/%v.texture.rgbe", frameNumber))
	writeDummy(fmt.Sprintf("data/%v.metal.blend.rgbe", frameNumber))

	// ---- scene ----
	type sensor struct {
		Camera, LookAt                               geom.Vec
		Distance, FOV                                float64
		Width, Height, Samples                       int
		IntIOR, ExtIOR, Abbe, FilmIOR, FilmThickness float64
		Albedo, SigmaT, G                            float64
		Instances                                    []instance
	}
	sensorTemplate := template.Must(template.New("scene").Parse(`
<scene version="2.0.0">
    <sensor type="thinlens" id="Camera-camera">
        <string name="fov_axis" value="larger"/>
        <float name="focus_distance" value="{{ .Distance }}"/>
        <float name="aperture_radius" value="1e-10"/>
        <float name="fov" value="{{ .FOV }}"/>
        <transform name="to_world">
            <lookat origin="{{ .Camera.X }}, {{ .Camera.Y }}, {{ .Camera.Z }}" target="{{ .LookAt.X }}, {{ .LookAt.Y }}, {{ .LookAt.Z }}" up="0, 1, 0"/>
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
    <emitter type="envmap" id="env">
        <string name="filename" value="mitsuba.rgbe"/>
        <float name="scale" value="1"/>
        <transform name="to_world">
            <rotate value="0, 1, 0" angle="90"/>
        </transform>
    </emitter>
    <integrator type="nanscrub">
        <integrator type="volpathmis">
            <integer name="max_depth" value="32"/>
        </integrator>
    </integrator>
    <medium id="medium1" type="homogeneous">
        <float name="albedo" value="{{ .Albedo }}"/>
        <float name="sigma_t" value="{{ .SigmaT }}"/>
        <phase type="hg">
            <float name="g" value="{{ .G }}"/>
        </phase>
    </medium>
    <shape type="shapegroup" id="glass">
        <shape type="ply">
            <string name="filename" value="mitsuba.ply"/>
            <ref id="medium1" name="interior"/>
            <bsdf type="dielectric">
                <float name="int_ior" value="{{ .IntIOR }}"/>
                <float name="ext_ior" value="{{ .ExtIOR }}"/>
                <float name="abbe" value="{{ .Abbe }}"/>
                <float name="film_thickness" value="{{ .FilmThickness }}"/>
                <float name="film_ior" value="{{ .FilmIOR }}"/>
            </bsdf>
        </shape>
    </shape>
{{range .Instances}}<shape type="instance"><ref id="glass"/><transform name="to_world"><scale value="{{ .Scale }}"/><rotate x="1" angle="{{ .Rot.X }}"/><rotate y="1" angle="{{ .Rot.Y }}"/><rotate z="1" angle="{{ .Rot.Z }}"/><translate x="{{ .Loc.X }}" y="{{ .Loc.Y }}" z="{{ .Loc.Z }}"/></transform></shape>
{{end}}</scene>
`))
	sensorFile, _ := os.Create("sensor.xml")
	err := sensorTemplate.Execute(sensorFile, sensor{
		Camera: cameraLoc, LookAt: focusPoint,
		Distance: cameraLoc.Minus(focusPoint).Len(), FOV: fov,
		Width: width, Height: height, Samples: samples,
		IntIOR: intIor, ExtIOR: extIor, Abbe: abbe, FilmIOR: filmIor, FilmThickness: filmThickness,
		Albedo: albedo, SigmaT: sigmaT, G: g,
		Instances: instances,
	})
	if err != nil {
		panic(err)
	}
	sensorFile.Close()
}

func main() {
	frame := flag.Int("frame", 0, "Specify frame")
	maxFrames := flag.Int("maxframes", 256, "Max frames")
	desiredTriangles := flag.Int("desiredtriangles", 2000000, "The desired number of triangles in the shape mesh")
	aspectRatio := flag.Float64("aspectratio", 19.0/13.0, "Aspect ratio (width/height); 19/13 is landscape")
	height := flag.Int("height", 13*320, "Height")
	samples := flag.Int("samples", 1024, "Samples")
	flag.Parse()
	fmt.Printf("frame: %v, maxFrames: %v\n", *frame, *maxFrames)
	dt := pi * 2 / float64(*maxFrames)
	renderSurfaces(*frame, dt, *desiredTriangles, *aspectRatio, *height, *samples)
}
