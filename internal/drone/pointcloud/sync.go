package pointcloud

import (
	"math"
	"slices"

	"github.com/vanya-egorov/swarm/internal/drone/sensors"
)

// Sample — тройка N,E,U либо roll,pitch,yaw по часам автопилота.
type Sample struct {
	BootS   float64
	A, B, C float64
	Angles  bool
}

type history []Sample

func (h *history) push(s Sample) {
	if len(*h) > 0 && s.BootS <= (*h)[len(*h)-1].BootS {
		return
	}
	*h = append(*h, s)
	if len(*h) > 64 {
		*h = (*h)[1:]
	}
}

// Интерполяция без экстраполяции. Через границу ±π идём по короткой дуге.
func (h history) at(t float64) (Sample, bool) {
	for i, b := range h {
		if b.BootS == t {
			return b, true
		}
		if b.BootS < t {
			continue
		}
		if i == 0 {
			return Sample{}, false
		}
		a := h[i-1]
		dt := b.BootS - a.BootS
		if dt > 0.2+1e-9 {
			return Sample{}, false
		}
		lerp := func(x, y float64) float64 {
			d := y - x
			if b.Angles {
				d = math.Remainder(d, 2*math.Pi)
			}
			return x + d*((t-a.BootS)/dt)
		}
		return Sample{A: lerp(a.A, b.A), B: lerp(a.B, b.B), C: lerp(a.C, b.C)}, true
	}
	return Sample{}, false
}

// Synchronizer обслуживает один SystemID. OffsetS = time_boot_ms/1000 − TimeS.
type Synchronizer struct {
	OffsetS            float64
	position, attitude history
	pending            []sensors.Frame
	Dropped            int
}

func (s *Synchronizer) Observe(v Sample) {
	if v.Angles {
		s.attitude.push(v)
	} else {
		s.position.push(v)
	}
}

func (s *Synchronizer) Queue(f sensors.Frame) {
	if len(s.pending) == 32 {
		s.pending = slices.Delete(s.pending, 0, 1)
		s.Dropped++
	}
	s.pending = append(s.pending, f)
}

// Flush ждёт обе правые границы, даже если сообщения поступили в разном порядке.
func (s *Synchronizer) Flush(send func(sensors.Frame)) {
	for len(s.pending) > 0 {
		f := s.pending[0]
		t := f.TimeS + s.OffsetS
		if len(s.position) == 0 || len(s.attitude) == 0 || s.position[len(s.position)-1].BootS < t || s.attitude[len(s.attitude)-1].BootS < t {
			return
		}
		s.pending = s.pending[1:]
		p, ok := s.position.at(t)
		a, valid := s.attitude.at(t)
		if !ok || !valid {
			s.Dropped++
			continue
		}
		f.Pose = sensors.Pose{NorthM: p.A, EastM: p.B, UpM: p.C, RollRad: a.A, PitchRad: a.B, YawRad: a.C}
		send(f)
	}
}

func (s *Synchronizer) Pending() int { return len(s.pending) }
