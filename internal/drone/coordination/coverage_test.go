package coordination

import (
	"bytes"
	"encoding/json"
	"math"
	"strings"
	"testing"
	"time"
)

func TestCoverageStatusFitsHeartbeatAndIsCopied(t *testing.T) {
	status := Status{Started: true, Progress: 4, PositionValid: true,
		LatitudeDeg: -89.99999999, LongitudeDeg: 179.99999999, AltitudeM: 2.49999999,
		Coverage: bytes.Repeat([]byte{255}, 512), PlanID: strings.Repeat("a", 64),
		Mode: strings.Repeat("m", 32), Fault: strings.Repeat("f", 256)}
	packet := Message{Version: 1, ClusterID: strings.Repeat("a", 128), From: 255, Kind: heartbeat,
		Term: math.MaxUint64, Round: math.MaxUint64, Generation: math.MaxUint64, Sequence: math.MaxUint64,
		LeaseRound: math.MaxUint64, Status: status}
	data, err := json.Marshal(packet)
	if err != nil || len(data) > maxPacketSize {
		t.Fatalf("maximum coverage heartbeat cannot be sent: %d bytes, %v", len(data), err)
	}
	a := &Agent{config: testConfig(1)}
	if err := a.Update(status); err != nil {
		t.Fatal(err)
	}
	status.Coverage[0] = 0
	if a.local.Coverage[0] != 255 {
		t.Fatal("Update retained mutable caller bitmap")
	}
	a.snapshot.Peers = []PeerState{{SystemID: 1, Status: a.local}}
	snapshot := a.Snapshot()
	snapshot.Peers[0].Status.Coverage[0] = 0
	if a.snapshot.Peers[0].Status.Coverage[0] != 255 {
		t.Fatal("Snapshot exposed engine bitmap")
	}
}

func TestPreviouslyObservedCoverageSurvivesPeerRestart(t *testing.T) {
	now := time.Now()
	e, err := newEngine(testConfig(1), &memoryStore{}, now)
	if err != nil {
		t.Fatal(err)
	}
	packet := Message{Version: 1, ClusterID: e.config.ClusterID, From: 2,
		Kind: statusMessage, Generation: 1, Sequence: 1, Status: Status{Coverage: []byte{3}}}
	if _, err := e.handle(now, packet); err != nil {
		t.Fatal(err)
	}
	packet.Generation, packet.Status.Coverage = 2, nil
	if _, err := e.handle(now, packet); err != nil {
		t.Fatal(err)
	}
	if got := e.peers[2].Status.Coverage; !bytes.Equal(got, []byte{3}) {
		t.Fatalf("restart erased previously observed cells: %v", got)
	}
}

func TestLandingHistoryCanPublishLostGroundState(t *testing.T) {
	a := &Agent{config: testConfig(1)}
	status := Status{Started: true, Progress: 1, Landed: true, PositionValid: true}
	if err := a.Update(status); err != nil {
		t.Fatal(err)
	}
	status.PositionValid, status.Armed, status.AltitudeM = false, true, 1
	if err := a.Update(status); err != nil {
		t.Fatal(err)
	}
	if a.local.PositionValid || !a.local.Armed {
		t.Fatal("stale landing proof remained current")
	}
}
