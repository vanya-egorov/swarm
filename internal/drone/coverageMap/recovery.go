package coverageMap

import (
	"context"
	"crypto/sha256"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coordination"
	"github.com/vanya-egorov/swarm/internal/drone/navigation"
	"github.com/vanya-egorov/swarm/internal/drone/route"
	"github.com/vanya-egorov/swarm/internal/drone/telemetry"
)

// RecoveryTask закрепляет часть оставшейся змейки за одним исправным соседом.
type RecoveryTask struct {
	SystemID  uint8
	Waypoints []route.Waypoint
}

// RecoveryPlan согласуется обоими исполнителями по хешу неизменных исходных данных.
// Посадка подтверждается отдельным событием LandAndConfirm, не номером этапа или потерей связи.
type RecoveryPlan struct {
	ID              string
	FailedID        uint8
	FailedProgress  int
	LandedConfirmed bool
	FailedCoverage  []byte
	Tasks           []RecoveryTask
}

func landingProof(peer coordination.PeerState, maxAge time.Duration) bool {
	age := time.Since(peer.ReceivedAt)
	return peer.Status.Landed && !peer.Status.Armed && peer.Status.PositionValid &&
		math.Abs(peer.Status.AltitudeM) < 0.15 && age >= 0 && age < maxAge
}

func (s *missionSession) report() CoverageReport {
	s.mu.Lock()
	defer s.mu.Unlock()
	c := s.mission.Config
	snapshot := s.agent.Snapshot()
	grid, _ := NewCoverageGrid(c.Area, c.CellSizeM)
	report := CoverageReport{RunID: c.RunID, SystemID: c.Network.SystemID,
		SchemaVersion: 1, UpdatedAt: time.Now().UTC(), LeaderID: snapshot.LeaderID,
		Quorum: snapshot.Quorum, Vehicles: snapshot.Peers,
		ByVehicle: make(map[uint8]CoverageSummary), Recovery: s.recovery, BeforeRecovery: s.beforeRecovery}
	for _, peer := range snapshot.Peers {
		local, _ := NewCoverageGrid(c.Area, c.CellSizeM)
		local.Merge(peer.Status.Coverage)
		report.ByVehicle[peer.SystemID] = local.Summary()
		grid.Merge(peer.Status.Coverage)
	}
	// The local final status can be newer than the network loop's last snapshot.
	localStatus := s.status
	localStatus.Coverage = append([]byte(nil), s.status.Coverage...)
	found := false
	for i := range report.Vehicles {
		if report.Vehicles[i].SystemID == c.Network.SystemID {
			report.Vehicles[i] = coordination.PeerState{
				SystemID:   c.Network.SystemID,
				Status:     localStatus,
				ReceivedAt: report.UpdatedAt,
			}
			found = true
		}
	}
	if !found {
		report.Vehicles = append(
			report.Vehicles,
			coordination.PeerState{SystemID: c.Network.SystemID, Status: localStatus, ReceivedAt: report.UpdatedAt},
		)
	}
	grid.Merge(s.coverage.Bits)
	report.ByVehicle[c.Network.SystemID] = s.coverage.Summary()
	report.Summary = grid.Summary()
	return report
}

func (s *missionSession) recoveryDecision(peers []coordination.PeerState) (*RecoveryPlan, bool, error) {
	m := s.mission
	if len(peers) != len(m.Config.Network.Peers) {
		return nil, false, nil
	}
	var failed *coordination.PeerState
	for _, peer := range peers {
		if time.Since(peer.ReceivedAt) >= m.Config.Network.PeerTimeout {
			return nil, false, nil
		}
		if peer.Status.Healthy {
			if peer.Status.Progress < m.PrimaryStages {
				return nil, false, nil
			}
			continue
		}
		if failed != nil {
			return nil, false, errors.New("coverage incomplete: recovery needs two healthy survivors")
		}
		p := peer
		failed = &p
	}
	if failed == nil {
		return nil, true, nil
	}
	if !landingProof(*failed, m.Config.Network.PeerTimeout) {
		return nil, false, nil
	}
	if failed.SystemID != m.Assignments[1].SystemID {
		return nil, false, errors.New("coverage incomplete: recovery supports the middle strip only")
	}
	plan := &RecoveryPlan{FailedID: failed.SystemID, FailedProgress: failed.Status.Progress,
		LandedConfirmed: true, FailedCoverage: append([]byte(nil), failed.Status.Coverage...)}
	for _, a := range m.Assignments {
		if a.SystemID != failed.SystemID {
			plan.Tasks = append(plan.Tasks, RecoveryTask{SystemID: a.SystemID})
		}
	}
	// Повторяем последнюю начатую пару точек: иначе потерялся бы незавершённый отрезок до следующей точки.
	points := m.Assignments[1].Waypoints
	start := max(0, failed.Status.Progress-2) / 2 * 2
	lanes := (len(points) - start + 1) / 2
	firstCount := ((lanes + 1) / 2) * 2
	if lanes == 1 {
		firstCount = (len(points) - start + 1) / 2
	}
	for i := start; i < len(points); i++ {
		worker := 0
		if i-start >= firstCount {
			worker = 1
		}
		plan.Tasks[worker].Waypoints = append(plan.Tasks[worker].Waypoints, points[i])
	}
	if m.Config.MaxLegLengthM > 0 {
		for i := range plan.Tasks {
			for _, assignment := range m.Assignments {
				if assignment.SystemID != plan.Tasks[i].SystemID {
					continue
				}
				home := assignment.Waypoints[len(assignment.Waypoints)-1]
				points := append(plan.Tasks[i].Waypoints, home)
				points, err := subdivideWaypoints(Point{home.NorthM, home.EastM}, points, m.Config.MaxLegLengthM)
				if err != nil {
					return nil, false, err
				}
				plan.Tasks[i].Waypoints = points
			}
		}
	}
	data, err := json.Marshal(plan)
	if err != nil {
		return nil, false, err
	}
	plan.ID = fmt.Sprintf("%x", sha256.Sum256(data))
	return plan, true, nil
}

func (s *missionSession) awaitRecovery(ctx context.Context) error {
	ctx, cancel := context.WithTimeout(ctx, s.mission.Route.Flight.LandingTimeout+s.mission.Config.FailoverTimeout)
	defer cancel()
	ticker := time.NewTicker(s.mission.Config.Network.HeartbeatInterval)
	defer ticker.Stop()
	for {
		plan, ready, err := s.recoveryDecision(s.agent.Snapshot().Peers)
		if err != nil {
			return err
		}
		if ready {
			before := s.report().Summary
			id := "no-recovery"
			if plan != nil {
				id = plan.ID
			}
			s.mu.Lock()
			s.recovery, s.status.PlanID = plan, id
			if plan != nil {
				s.beforeRecovery = &before
			}
			s.mu.Unlock()
			if err := s.refresh(); err != nil {
				return err
			}
			break
		}
		select {
		case <-ctx.Done():
			return fmt.Errorf("coverage incomplete: landing proof unavailable: %w", ctx.Err())
		case <-ticker.C:
		}
	}
	for {
		s.mu.Lock()
		planID := s.status.PlanID
		s.mu.Unlock()
		snapshot := s.agent.Snapshot()
		agreed, healthy := snapshot.Quorum, 0
		for _, peer := range snapshot.Peers {
			if peer.Status.Healthy {
				healthy++
				agreed = agreed && peer.Status.PlanID == planID &&
					time.Since(peer.ReceivedAt) < s.mission.Config.Network.PeerTimeout
			}
		}
		if agreed && healthy >= 2 {
			return nil
		}
		select {
		case <-ctx.Done():
			return fmt.Errorf("coverage incomplete: recovery agreement unavailable: %w", ctx.Err())
		case <-ticker.C:
		}
	}
}

func (s *missionSession) setRecoveryBounds(expand bool) error {
	area := s.mission.Assignment.Area
	if expand {
		area = combinedArea(area, s.mission.Assignments[1].Area)
	}
	if navigator, ok := s.positions.(*navigation.Driver); ok {
		var launch Point
		for _, l := range s.mission.Config.Launches {
			if l.SystemID == s.mission.Config.Network.SystemID {
				launch = l.Position
			}
		}
		margin := s.mission.Config.MinSeparationM/2 + s.mission.Route.HorizontalToleranceM
		if err := navigator.ResetBounds(localBounds(area, launch, margin)); err != nil {
			return err
		}
	}
	s.mu.Lock()
	s.allowedArea = area
	s.mu.Unlock()
	return nil
}

// Continue исполняется в том же полёте: оба соседа согласуют план, затем по очереди
// входят в освобождённую полосу. Второй удерживает свою конечную точку с работающими сенсорами.
func (s *missionSession) Continue(ctx context.Context, before route.State, current route.PositionTarget) (int, error) {
	m := s.mission
	if !m.Config.RecoverLanded {
		return m.Config.Network.Stages + 1, nil
	}
	err := route.HoldWhile(
		ctx,
		s.positions,
		s.vehicle.States,
		before,
		m.Route,
		current,
		func(waitCtx context.Context) error {
			if err := s.Wait(waitCtx, m.PrimaryStages+1); err != nil {
				return err
			}
			return s.awaitRecovery(waitCtx)
		},
	)
	if err != nil {
		return 0, err
	}
	s.mu.Lock()
	plan := s.recovery
	s.mu.Unlock()
	if plan != nil {
		s.logger.Info("coverage recovery agreed", "systemId", before.SystemID, "failedId", plan.FailedID,
			"planId", plan.ID, "failedProgress", plan.FailedProgress)
	}
	stage := m.PrimaryStages + 1
	slots := recoveryStageSlots(m.Config, m.PrimaryStages-1)
	for worker := range 2 {
		active := plan != nil && plan.Tasks[worker].SystemID == before.SystemID
		var targets []route.PositionTarget
		if active {
			targets, err = route.TargetsFrom(&telemetry.Position{LatitudeDeg: m.Config.Origin.LatitudeDeg,
				LongitudeDeg: m.Config.Origin.LongitudeDeg}, plan.Tasks[worker].Waypoints)
			if err != nil {
				return 0, err
			}
			if m.Config.MaxLegLengthM == 0 {
				targets = append(targets, current)
			}
			if len(targets) > slots {
				return 0, errors.New("coverage recovery route exceeds stage budget")
			}
			if err := s.setRecoveryBounds(true); err != nil {
				return 0, err
			}
		}
		home := current
		for i := range slots {
			target := home
			if i < len(targets) {
				target = targets[i]
			}
			if err := route.RunAirborneStage(ctx, s.positions, s.vehicle.States, before, m.Route, s,
				stage, current, target); err != nil {
				return 0, fmt.Errorf("coverage recovery stage %d: %w", stage, err)
			}
			if active && i < len(targets)-1 {
				s.logger.Info("coverage recovery waypoint reached", "systemId", before.SystemID,
					"failedId", plan.FailedID, "planId", plan.ID, "index", i+1, "stage", stage)
			}
			current = target
			stage++
		}
		if active {
			if err := s.setRecoveryBounds(false); err != nil {
				return 0, err
			}
		}
	}
	return stage, nil
}
