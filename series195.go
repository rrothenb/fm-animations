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
	"sync/atomic"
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
var pow = math.Pow
var sqrt = math.Sqrt
var pi = math.Pi
var abs = math.Abs
var min = math.Min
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

func pushout(x, duty, degree float64) float64 {
	return spow(pow(x, duty)*2-1, degree)/2 + .5
}

func strength(n int, x float64) float64 {
	return pow(2.25, sin(float64(n)*(x+float64(n)/10)))
}

// st[n] caches strength(n, t) for the frame's t: every texture uses the same t, so
// these ~15 pow+sin calls per texture evaluation only need doing once per frame.
var st [12]float64

func initStrengths(t float64) {
	for _, n := range []int{2, 3, 5, 7, 11} {
		st[n] = strength(n, t)
	}
}

func radius(u, v, t float64) float64 {
	a := 1 - landBlendTexture(u, v, t)
	texture := a*.05*shapeTexture(3, 1.25, u, v, t) + (1-a)*.1*pow(shapeTexture2(3, 1.25, u, v, t)/2+.5, 4)
	return 1.0 - texture*blendTexture(u, v, t)
}

// blendTexture is the null-vs-surface cutout weight (also scales the relief in radius).
func blendTexture(u, v, t float64) float64 {
	return spow(shapeTexture(1, 1, u, v, t), .01)/2 + .5
}

func mustCreate(path string) *os.File {
	f, err := os.Create(path)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	return f
}

// parallelFor runs f(0..n-1) across all cores.
func parallelFor(n int, f func(i int)) {
	var next int64 = -1
	var wg sync.WaitGroup
	for w := 0; w < runtime.NumCPU(); w++ {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for {
				i := int(atomic.AddInt64(&next, 1))
				if i >= n {
					return
				}
				f(i)
			}
		}()
	}
	wg.Wait()
}

func putF32(b []byte, x float64) []byte {
	return binary.LittleEndian.AppendUint32(b, math.Float32bits(float32(x)))
}

type SLR2 struct {
	Width  float64
	Height float64
	Lens   float64
	FStop  float64
	Focus  float64

	trans    *geom.Mtx
	position geom.Vec
	target   geom.Vec
}

var zAxis = geom.Dir{0, 0, 1}

// NewSLR constructs a new camera with 35mm sensor full-frame / 50mm lens defaults.
func NewSLR2() *SLR2 {
	s := &SLR2{
		Width:    0.036,
		Height:   0.036,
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
	return false
	cameraSpaceTransform := s.trans.Inverse()
	projectedPoint := cameraSpaceTransform.MultPoint(point)
	//fmt.Printf("\npoint: %#v\nprojectedPoint: %#v\ncameraSpaceTransform: %#v\n", point, projectedPoint, cameraSpaceTransform)
	factor := .5
	aspectRatio := s.Width / s.Height
	if projectedPoint.X < projectedPoint.Z*factor*aspectRatio || projectedPoint.X > -projectedPoint.Z*factor*aspectRatio {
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

func sphere(u, v, t float64) geom.Vec {
	return geom.Vec{
		sin(v/2.0) * cos(u),
		sin(v/2.0) * sin(u),
		cos(v / 2.0),
	}
}

func spherePart(u, v, t float64) geom.Vec {
	return geom.Vec{
		sin(v/8.0) * cos(u),
		sin(v/8.0) * sin(u),
		1,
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
	return geom.Vec{0, 0, -.6}
}

func focusPath(t float64) geom.Vec {
	return geom.Vec{0, 0, 1}
}

func pathWrapper(u, v, r float64, path func(x float64) geom.Vec) geom.Vec {
	delta := .01
	center := path(v)
	normal, _ := path(v + delta).Minus(path(v - delta)).Unit()
	sinVec, _ := normal.Cross(geom.Dir{0, 0, 1})
	cosVec, _ := normal.Cross(sinVec)
	return cosVec.Scaled(r * cos(u)).Plus(sinVec.Scaled(r * sin(u))).Plus(center)
}

func knot(t float64) geom.Vec {
	return unitLissajousKnot(t, 19, 20, 21)
}

func shape(u, v, t float64) geom.Vec {
	return spherePart(u, v, t)
}

func shapeTexture(f, a, u, v, t float64) float64 {
	loc := shape(u, v, t).Scaled(f * 2 * pi)
	return sin(
		a*st[2]*sin(a*st[11]*loc.X) +
			a*st[3]*sin(a*st[5]*loc.Y+a*st[2]*sin(a*st[11]*loc.Y)) +
			a*st[5]*sin(a*st[3]*loc.Z) + a*st[3]*sin(a*st[7]*loc.X-a*st[7]*loc.Y) +
			.1*a*st[7]*sin(loc.X*loc.Y+.1*a*st[5]*sin(loc.X*loc.Z+.1*a*st[11]*sin(loc.Z*loc.Y))))
}

func shapeTexture2(f, a, u, v, t float64) float64 {
	loc := shape(u, v, t).Scaled(f * 2 * pi)
	return sin(loc.Y + loc.X +
		0.333*st[2]*sin(.333*st[3]*loc.X+.333*st[2]*sin(.333*st[7]*loc.Y)) +
		0.333*st[3]*sin(.333*st[5]*loc.Y+.333*st[3]*sin(.333*st[5]*loc.X)) +
		0.333*st[5]*sin(.333*st[7]*loc.X-.333*st[5]*loc.Y+.333*st[3]*sin(.333*st[2]*loc.X)+.333*st[3]*sin(.333*st[5]*loc.Y)))
}

func landBlendTexture(u, v, t float64) float64 {
	baseTexture := shapeTexture(1.1, 1.1, u, v, t)
	texture := pow(baseTexture/2+.5, pow(20, spow(sin(16*t), .1)))*2 - 1
	return spow(texture, pow(10, sin(5*t)-1))/2 + .5
}

func uv2xyz(u, v, t float64, radius func(u, v, t float64) float64) geom.Vec {
	loc := shape(u, v, t)
	return loc.Scaled(radius(u, v, t))
}

func index2radians(index float64, n int) float64 {
	return index / float64(n) * pi * 2
}

func renderSurfaces(frameNumber int, pixels int, maxSubdivisions int, dt float64, desiredTriangles int, texRes int, envSize int) {
	t := float64(frameNumber) * dt
	initStrengths(t)
	cameraLoc := cameraPath(t)
	focusPoint := focusPath(t)
	c := NewSLR2().MoveTo(cameraLoc).LookAt(focusPoint)
	distance := cameraLoc.Minus(focusPoint).Len() - .4
	fmt.Printf("\ncameraLoc: %v\nfocusPoint: %v\ndistance: %v\nt: %#v\ncamera: %#v\n", cameraLoc, focusPoint, distance, t, c)
	nU := int(float64(pixels) / distance * 3)
	if nU > maxSubdivisions {
		nU = maxSubdivisions
	}
	nV := nU
	numTriangles := 0
	totalWidth := 0.0
	totalHeight := 0.0
	minDistance := 100.0
	maxDistance := 0.0
	maxX := 0.0
	maxY := 0.0
	maxZ := 0.0
	minU := 500
	minV := 500
	maxU := 0
	maxV := 0
	minZ := 1.0
	closestPoint := geom.Vec{0, 0, 0}
	// Probe pass on a 501x501 grid: evaluate in parallel, then reduce serially in the
	// original order so the sums (and hence nU/nV) are bit-identical.
	const probeN = 501
	type probe struct {
		vertex        geom.Vec
		visible       bool
		width, height float64
	}
	probes := make([]probe, probeN*probeN)
	parallelFor(probeN, func(uIndex int) {
		for vIndex := 0; vIndex < probeN; vIndex++ {
			p := &probes[uIndex*probeN+vIndex]
			p.vertex = uv2xyz(index2radians(float64(uIndex), 500), index2radians(float64(vIndex), 500), t, radius)
			p.visible = !c.invisible(p.vertex)
			if p.visible {
				vertexLeft := uv2xyz(index2radians(float64(uIndex-1), 500), index2radians(float64(vIndex), 500), t, radius)
				vertexBelow := uv2xyz(index2radians(float64(uIndex), 500), index2radians(float64(vIndex-1), 500), t, radius)
				p.width = p.vertex.Minus(vertexLeft).Len()
				p.height = p.vertex.Minus(vertexBelow).Len()
			}
		}
	})
	for uIndex := 0; uIndex <= 500; uIndex++ {
		for vIndex := 0; vIndex <= 500; vIndex++ {
			p := probes[uIndex*probeN+vIndex]
			vertex := p.vertex
			if p.visible {
				numTriangles++
				totalWidth += p.width
				totalHeight += p.height
				minDistance = math.Min(minDistance, vertex.Len())
				maxDistance = math.Max(maxDistance, vertex.Len())
				maxX = math.Max(maxX, math.Abs(vertex.X))
				maxY = math.Max(maxY, math.Abs(vertex.Y))
				maxZ = math.Max(maxZ, math.Abs(vertex.Z))
				minZ = math.Min(minZ, vertex.Z)
				if minU > uIndex {
					minU = uIndex
				}
				if minV > vIndex {
					minV = vIndex
				}
				if maxU < uIndex {
					maxU = uIndex
				}
				if maxV < vIndex {
					maxV = vIndex
				}
				if cameraLoc.Minus(closestPoint).Len() > cameraLoc.Minus(vertex).Len() {
					closestPoint = vertex
				}
			}
		}
	}
	//boundingSpheroid := surface.UnitSphere(material.Mirror(1)).Scale(geom.Vec{maxX*.95, maxY*.95, maxZ*.95})
	// dir, _ := focusPoint.Minus(cameraLoc).Unit()
	// _, distance = surface.UnitSphere(material.Mirror(1)).Scale(geom.Vec{.075, .075, .075}).Intersect(geom.NewRay(cameraLoc, dir), 10.0)
	// distance = cameraLoc.Minus(closestPoint).Len()
	//distance = cameraLoc.Len()
	fmt.Printf("minDistance: %v, maxDistance: %v, distance: %v, len: %v, maxX: %v, maxY: %v, maxZ: %v\n", minDistance, maxDistance, distance, cameraLoc.Len(), maxX, maxY, maxZ)
	ratio := totalWidth / totalHeight
	fmt.Println(totalWidth, totalHeight, ratio)
	fmt.Println(numTriangles)
	nU = int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * 500)
	nV = int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * 500)
	for nV > 15000 {
		ratio = ratio * 10
		nU = int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * 500)
		nV = int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * 500)
	}
	startUIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * float64(minU))
	endUIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)*ratio) * float64(maxU))
	startVIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * float64(minV))
	endVIndex := int(sqrt(float64(desiredTriangles)/float64(numTriangles*2)/ratio) * float64(maxV))
	fmt.Printf("distance from center: %v, distance from focal point: %v, nU: %v, nV: %v\n", cameraLoc.Len(), distance, nU, nV)
	vertexIndicies := make([][]int32, nU+1)
	numVerticies := 0
	plyDataPath := fmt.Sprintf("data/%v.data.ply", frameNumber)
	plyData := mustCreate(plyDataPath)
	defer plyData.Close()
	PlyDataBuffered := bufio.NewWriterSize(plyData, 1<<22)
	// Vertices: rows are computed in parallel a chunk at a time (bounded memory),
	// then indexed and written serially in order. Positions are computed with a
	// one-vertex halo so each normal is the central difference of its mesh
	// neighbours, i.e. it matches the geometry actually rendered.
	const chunkRows = 256
	cols := endVIndex - startVIndex + 3 // vIndex startVIndex-1 .. endVIndex+1
	posRows := make([][]geom.Vec, chunkRows+2)
	rowBytes := make([][]byte, chunkRows)
	rowVisible := make([][]bool, chunkRows)
	for chunkStart := startUIndex; chunkStart <= endUIndex; chunkStart += chunkRows {
		rows := endUIndex - chunkStart + 1
		if rows > chunkRows {
			rows = chunkRows
		}
		parallelFor(rows+2, func(i int) {
			uIndex := chunkStart - 1 + i
			if posRows[i] == nil {
				posRows[i] = make([]geom.Vec, cols)
			}
			for j := 0; j < cols; j++ {
				vIndex := startVIndex - 1 + j
				posRows[i][j] = uv2xyz(index2radians(float64(uIndex), nU), index2radians(float64(vIndex), nV), t, radius)
			}
		})
		parallelFor(rows, func(i int) {
			uIndex := chunkStart + i
			left, cur, right := posRows[i], posRows[i+1], posRows[i+2]
			buf := rowBytes[i][:0]
			vis := rowVisible[i][:0]
			for vIndex := startVIndex; vIndex <= endVIndex; vIndex++ {
				j := vIndex - startVIndex + 1
				vertex := cur[j]
				if c.invisible(vertex) {
					vis = append(vis, false)
					continue
				}
				vis = append(vis, true)
				normal, ok := left[j].Minus(right[j]).Cross(cur[j+1].Minus(cur[j-1])).Unit()
				if !ok {
					// pole: the whole u ring collapses to one point, use the next ring
					normal, _ = left[j+1].Minus(right[j+1]).Cross(cur[j+1].Minus(cur[j])).Unit()
				}
				buf = putF32(buf, vertex.X)
				buf = putF32(buf, vertex.Y)
				buf = putF32(buf, vertex.Z)
				buf = putF32(buf, normal.X)
				buf = putF32(buf, normal.Y)
				buf = putF32(buf, normal.Z)
				buf = putF32(buf, index2radians(float64(uIndex-startUIndex), endUIndex-startUIndex)/pi/2)
				buf = putF32(buf, index2radians(float64(vIndex-startVIndex), endVIndex-startVIndex)/pi/2)
			}
			rowBytes[i] = buf
			rowVisible[i] = vis
		})
		for i := 0; i < rows; i++ {
			uIndex := chunkStart + i
			vertexIndicies[uIndex] = make([]int32, nV+1)
			for j, visible := range rowVisible[i] {
				vIndex := startVIndex + j
				if visible {
					vertexIndicies[uIndex][vIndex] = int32(numVerticies)
					numVerticies++
				} else {
					vertexIndicies[uIndex][vIndex] = -1
				}
			}
			PlyDataBuffered.Write(rowBytes[i])
		}
	}
	// Blend textures at their own resolution (at least the mesh grid, at least texRes
	// on the long side) so the near-step cutout and land edges don't stair-step in
	// low-triangle test renders. Mesh UVs run 0..1 vertex to vertex, so texel i is
	// sampled at its centre (i+.5)/texW of that range.
	meshW := endUIndex - startUIndex
	meshH := endVIndex - startVIndex
	texScale := 1.0
	if long := max(float64(meshW), float64(meshH)); long < float64(texRes) {
		texScale = float64(texRes) / long
	}
	texW := int(math.Round(float64(meshW) * texScale))
	texH := int(math.Round(float64(meshH) * texScale))
	blendArray := make([]float32, texW*texH*3)
	landBlendArray := make([]float32, texW*texH*3)
	parallelFor(texH, func(y int) {
		v := index2radians(float64(startVIndex)+(float64(y)+.5)/float64(texH)*float64(meshH), nV)
		for x := 0; x < texW; x++ {
			u := index2radians(float64(startUIndex)+(float64(x)+.5)/float64(texW)*float64(meshW), nU)
			b32 := float32(blendTexture(u, v, t))
			l32 := float32(landBlendTexture(u, v, t))
			k := (y*texW + x) * 3
			blendArray[k], blendArray[k+1], blendArray[k+2] = b32, b32, b32
			landBlendArray[k], landBlendArray[k+1], landBlendArray[k+2] = l32, l32, l32
		}
	})
	fmt.Printf("mesh grid: %vx%v, blend textures: %vx%v, envmap: %v\n", meshW, meshH, texW, texH, envSize)
	numFaces := 0
	face := make([]byte, 0, 26)
	for vIndex := startVIndex; vIndex < endVIndex; vIndex++ {
		for uIndex := startUIndex; uIndex < endUIndex; uIndex++ {
			topRight := vertexIndicies[uIndex][vIndex]
			topLeft := vertexIndicies[uIndex+1][vIndex]
			botRight := vertexIndicies[uIndex][vIndex+1]
			botLeft := vertexIndicies[uIndex+1][vIndex+1]
			if topRight == -1 || topLeft == -1 || botRight == -1 || botLeft == -1 {
				continue
			}
			face = face[:0]
			face = append(face, 3)
			face = binary.LittleEndian.AppendUint32(face, uint32(topRight))
			face = binary.LittleEndian.AppendUint32(face, uint32(botLeft))
			face = binary.LittleEndian.AppendUint32(face, uint32(topLeft))
			face = append(face, 3)
			face = binary.LittleEndian.AppendUint32(face, uint32(topRight))
			face = binary.LittleEndian.AppendUint32(face, uint32(botRight))
			face = binary.LittleEndian.AppendUint32(face, uint32(botLeft))
			PlyDataBuffered.Write(face)
			numFaces += 2
		}
	}
	envmapArray := make([]float32, envSize*envSize*3)
	parallelFor(envSize, func(vIndex int) {
		for uIndex := 0; uIndex < envSize; uIndex++ {
			u := float64(uIndex) / float64(envSize) * 2 * pi
			v := float64(vIndex) / float64(envSize) * pi
			envmapValue := float32(pow(sin(u/2), 60) * pow(sin(v), 60) * (shapeTexture(3, 2, u, v, t)/2 + .5))
			k := (vIndex*envSize + uIndex) * 3
			envmapArray[k], envmapArray[k+1], envmapArray[k+2] = envmapValue, envmapValue, envmapValue
		}
	})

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
	landBlendPath := fmt.Sprintf("data/%v.land.blend.rgbe", frameNumber)
	plyHeader := mustCreate(plyHeaderPath)
	mesh := MeshType{}
	mesh.NumVertices = numVerticies
	mesh.NumFaces = numFaces
	tmpl.Execute(plyHeader, mesh)
	envmap := mustCreate(envPath)
	rgbe.Encode(envmap, envSize, envSize, envmapArray)
	blend := mustCreate(blendPath)
	rgbe.Encode(blend, texW, texH, blendArray)
	landBlend := mustCreate(landBlendPath)
	rgbe.Encode(landBlend, texW, texH, landBlendArray)
	sensorFile := mustCreate("sensor.xml")

	type sensor struct {
		Camera    geom.Vec
		LookAt    geom.Vec
		Distance  float64
		FogRadius float64
		MinZ      float64
	}
	sensorTemplate, _ := template.New("some template").Parse(`
<scene version="2.0.0">
    <sensor type="thinlens" id="Camera-camera">
        <string name="fov_axis" value="larger"/>
        <float name="focus_distance" value="1"/>
        <float name="aperture_radius" value=".0000001"/>
        <float name="fov" value="40"/>
        <transform name="to_world">
            <lookat origin="{{ .Camera.X }}, {{ .Camera.Y }}, {{ .Camera.Z }}" target="{{ .LookAt.X }}, {{ .LookAt.Y }}, {{ .LookAt.Z }}" up="0, 1, 0"/>
        </transform>

        <sampler type="multijitter">
            <integer name="sample_count" value="240"/>
        </sampler>

        <film type="hdrfilm" id="film">
            <integer name="width" value="2432"/>
            <integer name="height" value="1664"/>
            <rfilter type="lanczos"/>
        </film>
    </sensor>
    <emitter type="envmap" id="Area_002-light">
        <string name="filename" value="mitsuba.rgbe"/>
        <float name="scale" value="10"/>
        <transform name="to_world">
            <rotate value="0, 1, 0" angle="135"/>
        </transform>
    </emitter>
  	<integrator type="nanscrub">
        <integrator type="path">
        </integrator>
	</integrator>
    <bsdf type="blendbsdf" id="object_bsdf">
        <texture type="bitmap" name="weight">
            <string name="filename" value="mitsuba.blend.rgbe"/>
            <string name="wrap_mode" value="clamp"/>
		    <boolean name="raw" value="true"/>
        </texture>
        <bsdf type="null">
        </bsdf>
        <bsdf type="blendbsdf">
            <texture type="bitmap" name="weight">
                <string name="filename" value="mitsuba.land.blend.rgbe"/>
                <string name="wrap_mode" value="clamp"/>
			    <boolean name="raw" value="true"/>
            </texture>
            <bsdf type="twosided">
                <bsdf type="roughconductor">
                    <float name="alpha" value=".01"/>
                    <spectrum name="eta" filename="spd/15.spd"/>
                    <spectrum name="k" filename="spd/11.spd"/>
                </bsdf>
            </bsdf>
            <bsdf type="twosided">
                <bsdf type="roughplastic">
                    <float name="alpha" value=".05"/>
                    <float name="int_ior" value="1.52"/>
                    <rgb name="diffuse_reflectance" value="0.5, 0.0, 0.0"/>
					<boolean name="nonlinear" value="true"/>
                	<string name="distribution" value="ggx"/>
                </bsdf>
            </bsdf>
        </bsdf>
    </bsdf>
    <shape type="shapegroup" id="my_shape_group">
        <shape type="ply">
            <string name="filename" value="mitsuba.ply"/>
            <transform name="to_world">
                <scale value="1"/>
                <translate x="0" y="0" z="0"/>
            </transform>
            <ref id="object_bsdf"/>
        </shape>
    </shape>

    <!-- Instantiate the shape group without any kind of transformation -->
    <shape type="instance">
        <ref id="my_shape_group"/>
        <transform name="to_world">
            <rotate z="1" angle="45"/>
        </transform>
    </shape>
   <shape type="ply">
        <string name="filename" value="paper.ply"/>
        <bsdf type="twosided">
            <bsdf type="diffuse">
                <rgb name="reflectance" value="0.8, 0.8, 0.8"/>
            </bsdf>
        </bsdf>
        <transform name="to_world">
            <scale value="1"/>
            <!-- paper.ply lies in x=0 (spans Y,Z, normal -x); rotate into the rectangle's z=0 plane, normal +z -->
            <rotate value="0, 1, 0" angle="90"/>
            <translate x="0" y="0" z="1.15"/>
        </transform>
    </shape>

</scene>
`)
	sensorTemplate.Execute(sensorFile, sensor{cameraLoc, focusPoint, distance, focusPoint.Minus(cameraLoc).Scaled(.5).Len(), minZ})
}

func main() {
	frame := flag.Int("frame", 0, "Specify frame")
	pixels := flag.Int("pixels", 256, "Specify height and width of generated image")
	maxSubdivisions := flag.Int("maxsubdivisions", 1000, "Max subdivisions")
	maxFrames := flag.Int("maxframes", 768, "Max frames")
	desiredTriangles := flag.Int("desiredtriangles", 0, "The desired number of triangles to render")
	texRes := flag.Int("texres", 8192, "Minimum long-side resolution of the blend textures")
	envSize := flag.Int("envsize", 4096, "Envmap resolution (the light is a narrow pow(.., 60) lobe)")
	flag.Parse()
	fmt.Printf("frame: %v, pixels: %v, maxSubdivisions: %v, maxFrames: %v\n", *frame, *pixels, *maxSubdivisions, *maxFrames)
	dt := pi * 2 / float64(*maxFrames)
	renderSurfaces(*frame, *pixels, *maxSubdivisions, dt, *desiredTriangles, *texRes, *envSize)
}
