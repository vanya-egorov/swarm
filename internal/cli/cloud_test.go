package cli

import (
	"bytes"
	"encoding/json"
	"log/slog"
	"math"
	"net"
	"strings"
	"testing"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coverageMap"
	"github.com/vanya-egorov/swarm/internal/drone/pointcloud"
	"github.com/vanya-egorov/swarm/internal/drone/sensors"
	"github.com/vanya-egorov/swarm/internal/drone/telemetry"
	mav "github.com/vanya-egorov/swarm/internal/mavlink/telemetry"
)

// Проверяем путь от двух независимых потоков до UDP и центроида в PLY.
func TestCloudUDP(t *testing.T) {
	t.Setenv("SWARM_CLOUD_OFFSET_S", "0")
	c, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1)})
	if err != nil {
		t.Fatal(err)
	}
	defer c.Close()
	mission := coverageMap.MissionConfig{RunID: "udp", Origin: coverageMap.MapOrigin{LatitudeDeg: 50, LongitudeDeg: 30}}
	source, reader := new(mav.TelemetrySource), new(sensors.UDPSource)
	stop, err := startCloud("mavlink", mission, source, reader, slog.Default(), c.LocalAddr().(*net.UDPAddr).Port)
	if err != nil {
		t.Fatal(err)
	}
	f := sensors.Frame{SystemID: 1, Session: "a", Version: 1, Sequence: 1, TimeS: 1.05}
	f.Lidar = sensors.Lidar{Resolution: 72, Layers: 1, MinRangeM: .1, MaxRangeM: 12}
	for range 72 {
		f.Lidar.RangesM = append(f.Lidar.RangesM, -1)
	}
	for i := range 10 {
		s := sensors.Sonar{MaxRangeM: 12, RangeM: 2, BearingRad: float64(i) * math.Pi / 4}
		if i == 8 {
			s.ElevationRad = math.Pi / 2
		}
		if i == 9 {
			s.ElevationRad = -math.Pi / 2
		}
		f.Sonars = append(f.Sonars, s)
	}
	reader.OnFrame(f)
	for i := range 2 {
		source.OnPosition(telemetry.Position{LatitudeDeg: 50, LongitudeDeg: 30, AltitudeMSLM: 100 + float64(i)*2, BootTime: time.Second + time.Duration(i)*100*time.Millisecond})
		source.OnAttitude(uint32(1000+i*100), 0, 0, float64(i))
	}
	stop()
	if err := c.SetReadDeadline(time.Now().Add(time.Second)); err != nil {
		t.Fatal(err)
	}
	buf := make([]byte, 8192)
	n, _, err := c.ReadFromUDP(buf)
	if err != nil {
		t.Fatal(err)
	}
	var p pointcloud.Packet
	if err := json.Unmarshal(buf[:n], &p); err != nil {
		t.Fatal(err)
	}
	if p.Mode != "mavlink" || p.RunID != "udp" || p.Frame.Pose.UpM != 101 || p.Frame.Pose.YawRad != .5 {
		t.Fatal(p.Frame.Pose)
	}
	g, _ := pointcloud.New(.1, 10)
	if err := g.Add(p.Frame, true); err != nil {
		t.Fatal(err)
	}
	var out bytes.Buffer
	if _, err := g.WritePLY(&out, 1); err != nil || !strings.HasSuffix(out.String(), "0.000000 0.000000 99.000000\n") {
		t.Fatal(out.String(), err)
	}
}
