package coverageMap

import (
	"testing"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coordination"
)

func TestRecoveryRequiresFreshExplicitLandingProof(t *testing.T) {
	c := missionTestConfig()
	c.RecoverLanded = true
	c.Route.Flight.MaxDistanceM = 20
	m, err := PrepareMission(c, 1)
	if err != nil {
		t.Fatal(err)
	}
	s := &missionSession{mission: m}
	for _, scenario := range []string{"landed", "disarmed-only", "airborne", "stale", "missing", "outer", "two-failures", "rearmed", "position-lost", "altitude-changed"} {
		t.Run(scenario, func(t *testing.T) {
			peers := []coordination.PeerState{}
			for id := uint8(1); id <= 3; id++ {
				peers = append(peers, coordination.PeerState{SystemID: id, ReceivedAt: time.Now(),
					Status: coordination.Status{Healthy: true, Ready: true, Started: true, Progress: m.PrimaryStages}})
			}
			peers[1].Status = coordination.Status{Started: true, Progress: 2, Landed: true, PositionValid: true}
			switch scenario {
			case "disarmed-only":
				peers[1].Status.Landed = false
			case "airborne":
				peers[1].Status.Landed, peers[1].Status.Armed = false, true
			case "stale":
				peers[1].ReceivedAt = time.Now().Add(-time.Hour)
			case "missing":
				peers = append(peers[:1], peers[2])
			case "outer":
				peers[0].Status, peers[1].Status = peers[1].Status, peers[0].Status
			case "two-failures":
				peers[2].Status = peers[1].Status
			case "rearmed":
				peers[1].Status.Armed = true
			case "position-lost":
				peers[1].Status.PositionValid = false
			case "altitude-changed":
				peers[1].Status.AltitudeM = 1
			}
			plan, ready, err := s.recoveryDecision(peers)
			if scenario == "landed" {
				if err != nil || !ready || plan == nil || len(plan.Tasks) != 2 || len(plan.Tasks[0].Waypoints) == 0 ||
					len(plan.Tasks[1].Waypoints) == 0 {
					t.Fatalf("confirmed landing did not produce two tasks: %+v, %v", plan, err)
				}
			} else if ready || plan != nil {
				t.Fatalf("unsafe recovery authorized for %s", scenario)
			}
		})
	}
}

func TestRecoveryReachabilityCheckedBeforeTakeoff(t *testing.T) {
	c := missionTestConfig()
	c.RecoverLanded = true
	if _, err := PrepareMission(c, 1); err == nil {
		t.Fatal("unreachable recovery accepted")
	}
	c.Route.Flight.MaxDistanceM = 20
	one, err := PrepareMission(c, 1)
	if err != nil {
		t.Fatal(err)
	}
	two, err := PrepareMission(c, 3)
	if err != nil {
		t.Fatal(err)
	}
	if one.Config.Network.ClusterID != two.Config.Network.ClusterID || one.Config.Network.Stages <= one.PrimaryStages {
		t.Fatal("recovery stages disagree")
	}
}
