package pointcloud

import (
	"bytes"
	"encoding/binary"
	"math"
	"strings"
	"testing"

	"github.com/vanya-egorov/swarm/internal/drone/sensors"
)

func scan(id uint8) sensors.Frame {
	l := sensors.Lidar{Resolution: 72, Layers: 1, MinRangeM: .1, MaxRangeM: 12, HeightM: .18}
	for i := range l.Resolution {
		l.BearingsRad = append(l.BearingsRad, float64(i-36)*math.Pi/36)
		l.RangesM = append(l.RangesM, -1)
	}
	l.RangesM[36] = 2
	f := sensors.Frame{SystemID: id, TimeS: 1, Sequence: 1, Session: "test", Version: 1, Lidar: l}
	for i := range 10 {
		s := sensors.Sonar{MaxRangeM: 12, RangeM: 12, BearingRad: float64(i) * math.Pi / 4}
		if i == 8 {
			s.ElevationRad = math.Pi / 2
		}
		if i == 9 {
			s.ElevationRad = -math.Pi / 2
		}
		f.Sonars = append(f.Sonars, s)
	}
	return f
}

func TestMergeAndExport(t *testing.T) {
	g, _ := New(.2, 10)
	a, b := scan(1), scan(2)
	a.Pose = sensors.Pose{NorthM: .05, EastM: -.15, UpM: 3.1}
	b.Pose = sensors.Pose{NorthM: 2.05, EastM: -2.05, UpM: 3.1, YawRad: math.Pi / 2}
	for _, f := range []sensors.Frame{a, b} {
		if err := g.Add(f, true); err != nil {
			t.Fatal(err)
		}
	}
	if g.Add(b, true) == nil {
		t.Fatal("duplicate accepted")
	}
	var buf bytes.Buffer
	n, err := g.WritePLY(&buf, 2)
	if err != nil || n != 1 || !strings.Contains(buf.String(), "element vertex 1\n") || !strings.HasSuffix(buf.String(), "-0.100000 2.050000 3.280000\n") {
		t.Fatal(err, buf.String())
	}
}

func TestMountAndPitch(t *testing.T) {
	f := scan(1)
	f.Pose.RollRad = math.Pi / 2
	f.Pose.PitchRad = math.Pi / 2
	g, _ := New(.1, 10)
	if err := g.Add(f, false); err != nil {
		t.Fatal(err)
	}
	if len(g.cells) != 1 {
		t.Fatal(g.cells)
	}
	for _, v := range g.cells {
		if math.Abs(v.X-.18) > 1e-8 || math.Abs(v.Y) > 1e-8 || math.Abs(v.Z-2) > 1e-8 {
			t.Fatal(v)
		}
	}
}

func TestGroundAndCapacity(t *testing.T) {
	g, _ := New(.1, 1)
	f := scan(1)
	f.Lidar.RangesM[36] = -1
	f.Sonars[9].UpM = -.04
	f.Sonars[9].RangeM = 2
	if err := g.Add(f, true); err != nil {
		t.Fatal(err)
	}
	if err := g.Add(scan(2), true); err != nil {
		t.Fatal(err)
	}
	if g.RejectedHits != 1 || len(g.cells) != 1 || math.Abs(g.cells[[3]int64{0, 0, -21}].Z+2.04) > 1e-8 {
		t.Fatal(g)
	}
}

func TestSynchronizer(t *testing.T) {
	s := Synchronizer{OffsetS: .05}
	s.Queue(scan(1))
	s.Observe(Sample{BootS: 1, A: 2})
	s.Observe(Sample{BootS: 1.1, A: 4})
	s.Observe(Sample{BootS: 1, Angles: true, C: 179 * math.Pi / 180})
	s.Flush(func(sensors.Frame) { t.Fatal("extrapolated") })
	s.Observe(Sample{BootS: 1.1, Angles: true, C: -179 * math.Pi / 180})
	var out sensors.Frame
	s.Flush(func(f sensors.Frame) { out = f })
	if math.Abs(out.Pose.NorthM-3) > 1e-8 || math.Abs(out.Pose.YawRad-math.Pi) > 1e-8 {
		t.Fatal(out.Pose)
	}
	f := scan(1)
	f.TimeS = 1.2
	s.Queue(f)
	s.Observe(Sample{BootS: 1.5})
	s.Observe(Sample{BootS: 1.5, Angles: true})
	s.Flush(func(sensors.Frame) { t.Fatal("gap accepted") })
	if s.Dropped != 1 {
		t.Fatal(s.Dropped)
	}
}

// Один луч в левом верхнем углу смотрит вперёд и влево.
// При yaw=90° это восток и север. Дальномер-сонар не дублирует лидар.
func TestTerrainProjection(t *testing.T) {
	f := scan(1)
	f.Pose = sensors.Pose{UpM: 8.04, YawRad: math.Pi / 2}
	f.Lidar.RangesM[36] = -1
	f.Sonars[9].RangeM = 1
	f.TerrainMM = make([]byte, 968)
	binary.LittleEndian.PutUint16(f.TerrainMM, 8000)
	g, _ := New(.1, 10)
	if err := g.Add(f, true); err != nil {
		t.Fatal(err)
	}
	if len(g.cells) != 1 {
		t.Fatal(g.cells)
	}
	want := 8 * math.Tan(1.2) * 21 / 22
	for _, v := range g.cells {
		if math.Abs(v.X-want) > 1e-8 || math.Abs(v.Y-want) > 1e-8 || math.Abs(v.Z) > 1e-8 {
			t.Fatal(v)
		}
	}
	f.TerrainMM = f.TerrainMM[:967]
	if f.Validate() == nil {
		t.Fatal("truncated depth image accepted")
	}
}
