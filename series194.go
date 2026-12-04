//go:build ignore

package main

import (
	"bufio"
	"encoding/binary"
	"flag"
	"fmt"
	"math"
	"os"
	"text/template"

	"github.com/Opioid/rgbe"
	"github.com/hunterloftis/pbr/pkg/geom"
)

type MeshType struct {
	NumVertices int
	NumFaces    int
}

var sin = math.Sin
var cos = math.Cos
var pow = math.Pow
var sqrt = math.Sqrt
var pi = math.Pi
var abs = math.Abs
var max = math.Max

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

func circle(x float64) geom.Vec {
	return geom.Vec{sin(x), cos(x), 0}
}

func pathWrapper(u, v, r float64, path func(x float64) geom.Vec) geom.Vec {
	delta := .01
	center := path(v)
	normal, _ := path(v + delta).Minus(path(v - delta)).Unit()
	sinVec, _ := normal.Cross(geom.Dir{0, 0, 1})
	cosVec, _ := normal.Cross(sinVec)
	return cosVec.Scaled(r * cos(u)).Plus(sinVec.Scaled(r * sin(u))).Plus(center)
}

func cameraPath(t float64) geom.Vec {
	return circle(t).Scaled(2).Plus(geom.Vec{0, 0, 2})
}

func strength(x float64) float64 {
	return pow(4, sin(x)) //sin(x)*1.25 + 1.25
}

func texture(f, a, u, v, t float64) float64 {
	return sin(
		f*u + f*v + a*strength(.1+2*t)*sin(
			f*u+a*strength(.2+3*t)*sin(f*u)) + a*strength(.3+5*t)*sin(
			2*f*v+a*strength(.4+7*t)*sin(f*v)) + a*strength(.5+11*t)*sin(
			f*u+2*f*v) + a*strength(.6+13*t)*sin(3*f*u-f*v) + a*strength(.7+17*t)*sin(5*f*v-3*f*u))
}

func shape(x, a, b float64) float64 {
	return pow(spow(x, pow(2, a))/2+.5, pow(2, b))
}

func uv2xyz(u, v, t float64) geom.Vec {
	r := .75 + .1*texture(1, 1, u, v, t) + .0025*blendTexture(u, v, t)
	return pathWrapper(u, v+.1*texture(1, 1, u, v, t), r, circle)
}

func blendTexture(u, v, t float64) float64 {
	f := math.Round(15 + 10*cos(79*t)) // integer, so texture wraps at the u/v seams (relief would crack them)
	a := 5 + 3*cos(83*t)
	return shape(texture(f, a, u, v, t), 2.5*sin(19*t), 2.5*sin(23*t)) // shape applies pow(2, ·) itself: exponents 2^±2.5
}

func index2radians(index float64, n int) float64 {
	return index / float64(n) * pi * 2
}

func uvIndexToNormal(uIndex, vIndex, nU int, nV int, t float64) *geom.Dir {
	left := uv2xyz(index2radians(float64(uIndex)-.001, nU), index2radians(float64(vIndex), nV), t)
	right := uv2xyz(index2radians(float64(uIndex)+.001, nU), index2radians(float64(vIndex), nV), t)
	up := uv2xyz(index2radians(float64(uIndex), nU), index2radians(float64(vIndex)+.001, nV), t)
	down := uv2xyz(index2radians(float64(uIndex), nU), index2radians(float64(vIndex)-.001, nV), t)
	normal, _ := left.Minus(right).Cross(up.Minus(down)).Unit()
	return &normal
}

func renderSurfaces(frameNumber int, dt float64, desiredTriangles int) {
	t := float64(frameNumber) * dt
	envSize := 2048 // smooth lobe; power of 2 also avoids magick's fake black band
	cameraLoc := cameraPath(t)
	// horizontal (the film's larger axis), 20-32: with the hole a third up the
	// frame, the top corners leave the torus above ~33.75 (thinnest tube, r=.65)
	fov := 26 + sin(29*t)*6
	fmt.Printf("\ncameraLoc: %v\nt: %#v\n", cameraLoc, t)

	// coarse 500x500 pass over the whole surface: the u/v aspect of the
	// cells (so the final grid's quads come out square) and the bounding box
	const coarse = 500
	numSamples := 0
	totalWidth := 0.0
	totalHeight := 0.0
	maxX := -100.0
	maxY := -100.0
	maxZ := -100.0
	minX := 100.0
	minY := 100.0
	minZ := 100.0
	for uIndex := 0; uIndex <= coarse; uIndex++ {
		for vIndex := 0; vIndex <= coarse; vIndex++ {
			vertex := uv2xyz(index2radians(float64(uIndex), coarse), index2radians(float64(vIndex), coarse), t)
			numSamples++
			vertexLeft := uv2xyz(index2radians(float64(uIndex-1), coarse), index2radians(float64(vIndex), coarse), t)
			vertexBelow := uv2xyz(index2radians(float64(uIndex), coarse), index2radians(float64(vIndex-1), coarse), t)
			totalWidth += vertex.Minus(vertexLeft).Len()
			totalHeight += vertex.Minus(vertexBelow).Len()
			maxX = math.Max(maxX, vertex.X)
			maxY = math.Max(maxY, vertex.Y)
			maxZ = math.Max(maxZ, vertex.Z)
			minX = math.Min(minX, vertex.X)
			minY = math.Min(minY, vertex.Y)
			minZ = math.Min(minZ, vertex.Z)
		}
	}
	center := geom.Vec{(minX + maxX) / 2, (minY + maxY) / 2, (minZ + maxZ) / 2}
	fmt.Printf("len: %v, maxX: %v, maxY: %v, maxZ: %v, minZ: %v\n", cameraLoc.Len(), maxX, maxY, maxZ, minZ)

	// ---- view camera ----
	// Aim at the middle of the hole, a third of the way from the midplane up
	// to the top of the torus, and front-tilt the lens (Scheimpflug) so the
	// plane of sharp focus is the horizontal plane through that point, which
	// holds the hole's whole circumference at that height. Film stays square
	// to the lens axis, so front tilt changes focus only, not the framing.
	focusHeight := maxZ / 3
	focusPoint := geom.Vec{0, 0, focusHeight}
	distance := cameraLoc.Minus(focusPoint).Len()
	// lens axis dips below horizontal by alpha; the plane through the lens
	// parallel to the film meets z = focusHeight at distance J below the lens
	cosAlpha := sqrt(cameraLoc.X*cameraLoc.X+cameraLoc.Y*cameraLoc.Y) / distance
	hingeJ := (cameraLoc.Z - focusHeight) / cosAlpha
	focalLength := distance / 4
	// hinge rule: sin(tilt) = f/J. Scheimpflug (film, lens and focus planes
	// share a line) with the focus plane through the on-axis focus point then
	// fixes the draw: v = f/(cos(tilt) - f/d); reduces to fd/(d-f) at tilt 0
	tilt := math.Asin(focalLength / hingeJ)
	bellows := focalLength / (cos(tilt) - focalLength/distance)
	filmWidth := 2 * bellows * math.Tan(fov/2*pi/180)
	// back rise reframes without touching perspective or the focus plane. The
	// film inverts, so a negative rise moves the hole down: -H/6 puts it a
	// third of the way up the frame (checked with a marker render: 0.337)
	filmHeight := filmWidth * 1664 / 2432 // film resolution in the template below
	backRise := -filmHeight / 6
	// aperture radius, log-swept .001 to .06. Estimated blur on the tube top
	// (~.5 above the focus plane, ~2 from the lens, fov 30) is ~1300 px per
	// unit of aperture: ~1 px (barely there) up to ~80 px (very obvious)
	aperture := .001 * pow(60, cos(73*t)/2+.5)
	fmt.Printf("focus point: %v, distance: %v, focal length: %v, bellows: %v, front tilt: %v deg, film width: %v, back rise: %v, aperture: %v\n",
		focusPoint, distance, focalLength, bellows, tilt*180/pi, filmWidth, backRise, aperture)
	ratio := totalWidth / totalHeight
	fmt.Println(totalWidth, totalHeight, ratio)
	fmt.Println(numSamples)
	nU := int(sqrt(float64(desiredTriangles)/float64(numSamples*2)*ratio) * coarse)
	nV := int(sqrt(float64(desiredTriangles)/float64(numSamples*2)/ratio) * coarse)
	fmt.Printf("distance from center: %v, distance from focal point: %v, nU: %v, nV: %v\n", cameraLoc.Len(), distance, nU, nV)

	// vertices, u-major: vertex (u, v) has index u*(nV+1)+v. The u = nU and
	// v = nV rows duplicate u = 0 / v = 0 (unwelded seam).
	vertexIndex := func(uIndex, vIndex int) int32 { return int32(uIndex*(nV+1) + vIndex) }
	numVerticies := (nU + 1) * (nV + 1)
	plyDataPath := fmt.Sprintf("data/%v.data.ply", frameNumber)
	plyData, _ := os.Create(plyDataPath)
	PlyDataBuffered := bufio.NewWriterSize(plyData, 1<<20)
	le := binary.LittleEndian
	var vbuf [32]byte
	for uIndex := 0; uIndex <= nU; uIndex++ {
		for vIndex := 0; vIndex <= nV; vIndex++ {
			vertex := uv2xyz(index2radians(float64(uIndex), nU), index2radians(float64(vIndex), nV), t)
			normal := uvIndexToNormal(uIndex, vIndex, nU, nV, t)
			le.PutUint32(vbuf[0:], math.Float32bits(float32(vertex.X)))
			le.PutUint32(vbuf[4:], math.Float32bits(float32(vertex.Y)))
			le.PutUint32(vbuf[8:], math.Float32bits(float32(vertex.Z)))
			le.PutUint32(vbuf[12:], math.Float32bits(float32(normal.X)))
			le.PutUint32(vbuf[16:], math.Float32bits(float32(normal.Y)))
			le.PutUint32(vbuf[20:], math.Float32bits(float32(normal.Z)))
			le.PutUint32(vbuf[24:], math.Float32bits(float32(index2radians(float64(uIndex), nU)/pi/2)))
			le.PutUint32(vbuf[28:], math.Float32bits(float32(index2radians(float64(vIndex), nV)/pi/2)))
			PlyDataBuffered.Write(vbuf[:])
		}
	}

	// faces, plus one blend texel per quad (v rows, u columns)
	blendArray := make([]float32, 0, 3*nU*nV)
	numFaces := 0
	var fbuf [13]byte
	fbuf[0] = 3
	writeFace := func(a, b, c int32) {
		le.PutUint32(fbuf[1:], uint32(a))
		le.PutUint32(fbuf[5:], uint32(b))
		le.PutUint32(fbuf[9:], uint32(c))
		PlyDataBuffered.Write(fbuf[:])
		numFaces++
	}
	for vIndex := 0; vIndex < nV; vIndex++ {
		for uIndex := 0; uIndex < nU; uIndex++ {
			blendValue := float32(blendTexture(index2radians(float64(uIndex), nU), index2radians(float64(vIndex), nV), t))
			blendArray = append(blendArray, blendValue, blendValue, blendValue)
			topRight := vertexIndex(uIndex, vIndex)
			topLeft := vertexIndex(uIndex+1, vIndex)
			botRight := vertexIndex(uIndex, vIndex+1)
			botLeft := vertexIndex(uIndex+1, vIndex+1)
			writeFace(topRight, botLeft, topLeft)
			writeFace(topRight, botRight, botLeft)
		}
	}
	envmapArray := make([]float32, 0, 3*envSize*envSize)
	for vIndex := 0; vIndex < envSize; vIndex++ {
		for uIndex := 0; uIndex < envSize; uIndex++ {
			u := float64(uIndex) / float64(envSize) * 2 * pi
			v := float64(vIndex) / float64(envSize) * pi
			envmapValue := float32(pow(sin(u/2), 4) * pow(sin(v), 4))
			envmapArray = append(envmapArray, envmapValue, envmapValue, envmapValue)
		}
	}

	fmt.Println("Mitsuba!")
	PlyDataBuffered.Flush()
	plyData.Close()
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
	rgbe.Encode(blend, nU, nV, blendArray)
	sensorFile, _ := os.Create("sensor.xml")

	type sensor struct {
		Camera        geom.Vec
		LookAt        geom.Vec
		FocalLength   float64
		Bellows       float64
		FilmWidth     float64
		FrontTilt     float64
		BackRise      float64
		EnvX          float64
		EnvY          float64
		EnvZ          float64
		Aperture      float64
		IntIOR        float64
		Abbe          float64
		FilmIOR       float64
		FilmThickness float64
		Albedo        float64
		SigmaT        float64
		G             float64
	}
	sensorTemplate, _ := template.New("some template").Parse(`
<scene version="2.0.0">
    <sensor type="viewcamera" id="Camera-camera">
        <float name="focal_length" value="{{ .FocalLength }}"/>
        <float name="bellows_extension" value="{{ .Bellows }}"/>
        <float name="film_width" value="{{ .FilmWidth }}"/>
        <float name="front_tilt" value="{{ .FrontTilt }}"/>
        <float name="back_rise" value="{{ .BackRise }}"/>
        <float name="aperture_radius" value="{{ .Aperture }}"/>
        <boolean name="falloff" value="false"/>
        <transform name="to_world">
            <lookat origin="{{ .Camera.X }}, {{ .Camera.Y }}, {{ .Camera.Z }}" target="{{ .LookAt.X }}, {{ .LookAt.Y }}, {{ .LookAt.Z }}" up="0, 0, 1"/>
        </transform>

        <sampler type="multijitter">
            <integer name="sample_count" value="100"/>
        </sampler>

        <film type="hdrfilm" id="film">
            <integer name="width" value="2432"/>
            <integer name="height" value="1664"/>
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
            <integer name="max_depth" value="256"/> <!-- 32 lost ~28% of a white opaque medium -->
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
        <ref id="medium1" name="interior"/>
        <bsdf type="blendbsdf">
            <texture type="bitmap" name="weight">
                <string name="filename" value="mitsuba.blend.rgbe"/>
                <boolean name="raw" value="true"/>
            </texture>
            <bsdf type="dielectric">
                <float name="int_ior" value="{{ .IntIOR }}"/>
                <float name="ext_ior" value="1.00028"/>
                <float name="abbe" value="{{ .Abbe }}"/>
            </bsdf>
            <bsdf type="dielectric">
                <float name="int_ior" value="{{ .IntIOR }}"/>
                <float name="ext_ior" value="1.00028"/>
                <float name="abbe" value="{{ .Abbe }}"/>
                <float name="film_thickness" value="{{ .FilmThickness }}"/>
                <float name="film_ior" value="{{ .FilmIOR }}"/>
            </bsdf>
        </bsdf>
    </shape>
</scene>
`)
	r := 0.0
	r = max(r, center.Minus(geom.Vec{minX, minY, minZ}).Len())
	r = max(r, center.Minus(geom.Vec{minX, minY, maxZ}).Len())
	r = max(r, center.Minus(geom.Vec{minX, maxY, minZ}).Len())
	r = max(r, center.Minus(geom.Vec{minX, maxY, maxZ}).Len())
	r = max(r, center.Minus(geom.Vec{maxX, minY, minZ}).Len())
	r = max(r, center.Minus(geom.Vec{maxX, minY, maxZ}).Len())
	r = max(r, center.Minus(geom.Vec{maxX, maxY, minZ}).Len())
	r = max(r, center.Minus(geom.Vec{maxX, maxY, maxZ}).Len())
	fmt.Println("bounding sphere radius", r)

	unit := func(x float64) float64 { return x/2 + .5 }
	// glass: water (1.33) up to dense flint / near cubic-zirconia (2.0);
	// Abbe over the catalogue range, 20 (heavy flint) to 90 (fluorite crown)
	intIor := 1.33 + .67*unit(sin(31*t+.4))
	abbe := 20 + 70*unit(sin(37*t+1.1))
	// film index between air and the glass (like an AR coating) so the fork's
	// film model doesn't TIR before the bare interface would; 100-750nm optical
	filmIor := 1.00028 + (intIor-1.00028)*(.2+.6*unit(sin(53*t+2.1)))
	filmThickness := (100 + 650*unit(sin(59*t+.7))) / filmIor
	// medium: optical depth across the tube (diameter ~1.5) from 1e-3 (clear)
	// to 1e3 (opaque); albedo 0 (black) to 1 (white); g over (-1, 1)
	opticalDepth := pow(10, -3+6*unit(sin(41*t+1.7)))
	sigmaT := opticalDepth / 1.5
	albedo := unit(sin(43*t + .6))
	g := .99 * sin(47*t+2.4)
	fmt.Printf("int_ior: %v, abbe: %v, film_ior: %v, film_thickness: %v nm\n", intIor, abbe, filmIor, filmThickness)
	fmt.Printf("optical depth: %v (sigma_t %v), albedo: %v, g: %v\n", opticalDepth, sigmaT, albedo, g)

	err := sensorTemplate.Execute(
		sensorFile,
		sensor{
			Camera:        cameraLoc,
			LookAt:        focusPoint,
			FocalLength:   focalLength,
			Bellows:       bellows,
			FilmWidth:     filmWidth,
			FrontTilt:     tilt * 180 / pi,
			BackRise:      backRise,
			EnvX:          sin(61*t) * 175,
			EnvY:          sin(67*t) * 175,
			EnvZ:          sin(71*t) * 175,
			Aperture:      aperture,
			IntIOR:        intIor,
			Abbe:          abbe,
			FilmIOR:       filmIor,
			FilmThickness: filmThickness,
			Albedo:        albedo,
			SigmaT:        sigmaT,
			G:             g,
		})
	if err != nil {
		panic(err)
	}
	sensorFile.Close()
}

func main() {
	frame := flag.Int("frame", 0, "Specify frame")
	maxFrames := flag.Int("maxframes", 256, "Max frames")
	desiredTriangles := flag.Int("desiredtriangles", 0, "The desired number of triangles to render")
	flag.Parse()
	fmt.Printf("frame: %v, maxFrames: %v\n", *frame, *maxFrames)
	dt := pi * 2 / float64(*maxFrames)
	renderSurfaces(*frame, dt, *desiredTriangles)
}
