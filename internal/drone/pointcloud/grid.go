// Package pointcloud объединяет кадры роя в метрическое облако ENU.
package pointcloud

import (
	"bufio"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"

	"github.com/vanya-egorov/swarm/internal/drone/sensors"
)

// Point — восток, север, высота в метрах относительно общего начала карты.
type Point struct{ X, Y, Z float64 }

type voxel struct {
	Point
	hits uint64
}

// Grid принадлежит одному обработчику UDP. При заполнении уточняем только известные ячейки.
type Grid struct {
	size         float64
	limit        int
	cells        map[[3]int64]voxel
	last         map[uint8]sensors.Frame
	RejectedHits uint64
}

func New(size float64, limit int) (*Grid, error) {
	if !(size >= 0.001 && size <= 100) || limit < 1 {
		return nil, errors.New("invalid voxel size or capacity")
	}
	return &Grid{size: size, limit: limit, cells: make(map[[3]int64]voxel), last: make(map[uint8]sensors.Frame)}, nil
}

func (g *Grid) insert(p Point) {
	// Floor сохраняет границу ячеек по обе стороны от нуля.
	key := [3]int64{int64(math.Floor(p.X / g.size)), int64(math.Floor(p.Y / g.size)), int64(math.Floor(p.Z / g.size))}
	v, ok := g.cells[key]
	if !ok && len(g.cells) >= g.limit {
		g.RejectedHits++
		return
	}
	v.hits++
	n := float64(v.hits)
	v.X += (p.X - v.X) / n
	v.Y += (p.Y - v.Y) / n
	v.Z += (p.Z - v.Z) / n
	g.cells[key] = v
}

// Add принимает только один сеанс каждого борта, без повторов и отката времени.
func (g *Grid) Add(f sensors.Frame, ground bool) error {
	if err := f.Validate(); err != nil {
		return err
	}
	prev, ok := g.last[f.SystemID]
	if ok && (prev.Session != f.Session || prev.Sequence >= f.Sequence || prev.TimeS >= f.TimeS) {
		return errors.New("stale frame or changed sensor session")
	}
	p := f.Pose
	if math.Abs(p.NorthM) > 1e7 || math.Abs(p.EastM) > 1e7 || math.Abs(p.UpM) > 1e7 {
		return errors.New("pose outside local map")
	}
	g.last[f.SystemID] = f
	// Pose.Rotate вычисляет Rz(yaw) Ry(pitch) Rx(roll) и меняет знак Down.
	// Смещение датчика вращается вместе с корпусом. В PLY меняем порядок N,E на E,N.
	hit := func(x, y, z float64) {
		n, e, u := p.Rotate(x, y, z)
		g.insert(Point{p.EastM + e, p.NorthM + n, p.UpM + u})
	}
	l := f.Lidar
	for layer := range l.Layers {
		elevation := 0.0
		if l.Layers > 1 {
			elevation = l.VerticalFOVRad * (0.5 - float64(layer)/float64(l.Layers-1))
		}
		se, ce := math.Sincos(elevation)
		for i := range l.Resolution {
			r := l.RangesM[layer*l.Resolution+i]
			if r == -1 {
				continue
			}
			a := 2 * math.Pi * ((float64(i)+0.5)/float64(l.Resolution) - 0.5)
			if len(l.BearingsRad) > 0 {
				a = l.BearingsRad[i]
			}
			sa, ca := math.Sincos(a)
			hit(r*ce*ca, r*ce*sa, -l.HeightM-r*se)
		}
	}
	// После поворота крепления на +90° вокруг Y верх кадра направлен вперёд.
	// У planar глубина осевая, поэтому восстанавливаем луч через фокус в пикселях.
	if len(f.TerrainMM) > 0 {
		const side = 22
		scale := 2 * math.Tan(1.2) / side
		for i := range side * side {
			d := float64(binary.LittleEndian.Uint16(f.TerrainMM[i*2:])) / 1000
			if d < 0.1 || d >= 40 {
				continue
			}
			hit((10.5-float64(i/side))*scale*d, (float64(i%side)-10.5)*scale*d, d+.04)
		}
	}
	// Для широкого луча нижнего сонара считаем отражение лежащим на оси.
	s := f.Sonars[9]
	if ground && len(f.TerrainMM) == 0 && s.RangeM > 0 && s.RangeM < s.MaxRangeM {
		hit(s.ForwardM, s.RightM, s.RangeM-s.UpM)
	}
	return nil
}

// WritePLY записывает центроиды без создания второй копии облака.
func (g *Grid) WritePLY(w io.Writer, minHits uint64) (int, error) {
	count := 0
	for _, v := range g.cells {
		if v.hits >= minHits {
			count++
		}
	}
	if count == 0 {
		return 0, errors.New("no points passed the filter")
	}
	b := bufio.NewWriter(w)
	fmt.Fprintf(b, "ply\nformat ascii 1.0\ncomment ENU metres\nelement vertex %d\nproperty double x\nproperty double y\nproperty double z\nend_header\n", count)
	for _, v := range g.cells {
		if v.hits >= minHits {
			if _, err := fmt.Fprintf(b, "%.6f %.6f %.6f\n", v.X, v.Y, v.Z); err != nil {
				return 0, err
			}
		}
	}
	return count, b.Flush()
}

// Packet явно различает высоту мира Webots и высоту MSL автопилота.
type Packet struct {
	RunID string
	Mode  string
	Frame sensors.Frame
}

const Port = 15999
