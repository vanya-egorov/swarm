package coverageMap

import (
	"math"
	"testing"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coordination"
	"github.com/vanya-egorov/swarm/internal/drone/navigation"
	"github.com/vanya-egorov/swarm/internal/drone/route"
)

func checkLegs(t *testing.T, start Point, points []route.Waypoint, maximum float64) {
	t.Helper()
	for _, point := range points {
		if math.Hypot(point.NorthM-start.NorthM, point.EastM-start.EastM) > maximum+1e-8 {
			t.Fatal("leg exceeds distance limit", start, point)
		}
		if point.AltitudeM != 8 {
			t.Fatal("subdivision changed flight altitude")
		}
		start = Point{point.NorthM, point.EastM}
	}
}

func TestSubdivisionRejectsUnboundedRoute(t *testing.T) {
	if _, err := subdivideWaypoints(Point{}, []route.Waypoint{{NorthM: 100, AltitudeM: 8}}, 0.001); err == nil {
		t.Fatal("unbounded route allocation accepted")
	}
}

func TestHundredMetreMissionAtEightMetres(t *testing.T) {
	for _, direction := range []Direction{NorthSouth, EastWest} {
		config := missionTestConfig()
		config.Navigation = navigation.DefaultConfig()
		config.Area = Area{Max: Point{100, 100}}
		config.CellSizeM, config.MaxLegLengthM = 2, 5
		config.Coverage = Config{SwathWidthM: 8, LaneSpacingM: 4, AltitudeM: 8, Direction: direction}
		config.Route.Flight.MaxDistanceM = 100
		config.RecoverLanded = true
		for i := range config.Launches {
			point := Point{NorthM: (float64(i) + 0.5) * 100 / 3, EastM: 50}
			if direction == NorthSouth {
				point.NorthM, point.EastM = point.EastM, point.NorthM
			}
			config.Launches[i].Position = point
		}
		prepared, err := PrepareMission(config, 1)
		if err != nil {
			t.Fatal(direction, err)
		}
		if len(prepared.Route.Waypoints) <= 20 || prepared.Route.Flight.TargetAltitudeM != 8 {
			t.Fatal("large mission was not expanded at the requested altitude")
		}
		for i, assignment := range prepared.Assignments {
			checkLegs(t, config.Launches[i].Position, assignment.Waypoints, config.MaxLegLengthM)
		}
		peers := make([]coordination.PeerState, 3)
		for i := range peers {
			peers[i] = coordination.PeerState{SystemID: uint8(i + 1), ReceivedAt: time.Now(),
				Status: coordination.Status{Healthy: true, Started: true, Progress: prepared.PrimaryStages}}
		}
		peers[1].Status = coordination.Status{Started: true, Progress: 2, Landed: true, PositionValid: true}
		plan, ready, err := (&missionSession{mission: prepared}).recoveryDecision(peers)
		if err != nil || !ready || plan == nil {
			t.Fatal("large recovery plan failed", err)
		}
		for _, task := range plan.Tasks {
			a := prepared.Assignments[int(task.SystemID)-1]
			home := a.Waypoints[len(a.Waypoints)-1]
			checkLegs(t, Point{home.NorthM, home.EastM}, task.Waypoints, config.MaxLegLengthM)
			if task.Waypoints[len(task.Waypoints)-1] != home ||
				len(task.Waypoints) > recoveryStageSlots(config, prepared.PrimaryStages-1) {
				t.Fatal("recovery return or stage budget is invalid")
			}
		}
		config.Coverage.AltitudeM = 8.01
		if _, err := PrepareMission(config, 1); err == nil {
			t.Fatal("altitude beyond eight metres accepted")
		}
	}
}
