package cli

import (
	"encoding/json"
	"errors"
	"log/slog"
	"net"
	"os"
	"strconv"
	"sync/atomic"

	"github.com/vanya-egorov/swarm/internal/drone/coordinates"
	"github.com/vanya-egorov/swarm/internal/drone/coverageMap"
	"github.com/vanya-egorov/swarm/internal/drone/pointcloud"
	"github.com/vanya-egorov/swarm/internal/drone/sensors"
	"github.com/vanya-egorov/swarm/internal/drone/telemetry"
	mav "github.com/vanya-egorov/swarm/internal/mavlink/telemetry"
)

// startCloud отделяет сериализацию и сеть от контуров навигации и приёма MAVLink.
func startCloud(mode string, mission coverageMap.MissionConfig, source *mav.TelemetrySource, reader *sensors.UDPSource, logger *slog.Logger, port int) (func(), error) {
	if reader == nil || (mode != "webots" && mode != "mavlink") {
		return nil, errors.New("SWARM_CLOUD requires navigation and mode webots or mavlink")
	}
	var syncer pointcloud.Synchronizer
	if raw := os.Getenv("SWARM_CLOUD_OFFSET_S"); raw != "" {
		offset, err := strconv.ParseFloat(raw, 64)
		if err != nil || !coordinates.Finite(offset) {
			return nil, errors.New("invalid SWARM_CLOUD_OFFSET_S")
		}
		syncer.OffsetS = offset
	}
	conn, err := net.DialUDP("udp4", nil, &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1), Port: port})
	if err != nil {
		return nil, err
	}
	frames := make(chan sensors.Frame, 32)
	samples := make(chan pointcloud.Sample, 128)
	var lost atomic.Uint64
	reader.OnFrame = func(f sensors.Frame) {
		select {
		case frames <- f:
		default:
			lost.Add(1)
		}
	}
	if mode == "mavlink" {
		observe := func(v pointcloud.Sample) {
			select {
			case samples <- v:
			default:
				lost.Add(1)
			}
		}
		source.OnPosition = func(p telemetry.Position) {
			if !coordinates.ValidPosition(&p) || (p.LatitudeDeg == 0 && p.LongitudeDeg == 0) {
				return
			}
			xy := mission.Origin.Project(&p)
			observe(pointcloud.Sample{BootS: p.BootTime.Seconds(), A: xy.NorthM, B: xy.EastM, C: p.AltitudeMSLM})
		}
		source.OnAttitude = func(ms uint32, r, p, y float64) {
			if coordinates.Finite(r) && coordinates.Finite(p) && coordinates.Finite(y) {
				observe(pointcloud.Sample{BootS: float64(ms) / 1000, A: r, B: p, C: y, Angles: true})
			}
		}
	}
	done := make(chan struct{})
	go func() {
		defer close(done)
		defer conn.Close()
		send := func(f sensors.Frame) {
			data, err := json.Marshal(pointcloud.Packet{RunID: mission.RunID, Mode: mode, Frame: f})
			if err == nil {
				_, err = conn.Write(data)
			}
			if err != nil {
				lost.Add(1)
			}
		}
		for frames != nil || samples != nil {
			select {
			case f, ok := <-frames:
				if !ok {
					frames = nil
					continue
				}
				if mode == "webots" {
					send(f)
				} else {
					syncer.Queue(f)
				}
			case v, ok := <-samples:
				if !ok {
					samples = nil
					continue
				}
				syncer.Observe(v)
			}
			syncer.Flush(send)
		}
		logger.Info("cloud stream stopped", "lostEvents", lost.Load(), "unsynchronized", syncer.Dropped+syncer.Pending())
	}()
	return func() { close(frames); close(samples); <-done }, nil
}
