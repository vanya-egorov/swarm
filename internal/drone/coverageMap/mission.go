package coverageMap

import (
	"crypto/sha256"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"slices"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coordinates"
	"github.com/vanya-egorov/swarm/internal/drone/coordination"
	"github.com/vanya-egorov/swarm/internal/drone/navigation"
	"github.com/vanya-egorov/swarm/internal/drone/route"
	"github.com/vanya-egorov/swarm/internal/drone/telemetry"
)

// MapOrigin задаёт географическое начало общей метрической системы карты.
type MapOrigin struct{ LatitudeDeg, LongitudeDeg float64 }

// Launch задаёт известное место старта участника в системе карты.
type Launch struct {
	SystemID uint8
	Position Point
}

// MissionConfig описывает один неизменный запуск, одинаковый на всех агентах.
type MissionConfig struct {
	RunID                           string
	Area                            Area
	Origin                          MapOrigin
	Coverage                        Config
	Launches                        []Launch
	Network                         coordination.Config
	Route                           route.RouteCheckConfig
	Navigation                      navigation.Config
	CellSizeM                       float64
	MaxLegLengthM                   float64
	RecoverLanded                   bool
	MinSeparationM                  float64
	FailoverTimeout, BarrierTimeout time.Duration
}

// DefaultMissionConfig сохраняет ограничения полётов SITL и задаёт интервалы координации.
func DefaultMissionConfig() MissionConfig {
	return MissionConfig{
		Coverage:        DefaultConfig(),
		Network:         coordination.DefaultConfig(),
		Navigation:      navigation.DefaultConfig(),
		Route:           route.DefaultRouteCheckConfig(),
		MinSeparationM:  4,
		CellSizeM:       1,
		FailoverTimeout: 12 * time.Second,
		BarrierTimeout:  120 * time.Second,
	}
}

// PreparedMission содержит проверенный локальный маршрут и общую идентичность задания.
type PreparedMission struct {
	Config         MissionConfig
	Assignment     Assignment
	Route          route.RouteCheckConfig
	ExpectedLaunch route.PositionTarget
	Assignments    []Assignment
	PrimaryStages  int
}

// PrepareMission проверяет маршруты всех участников до открытия сети и любых полётных команд.
// Короткие маршруты дополнены удержанием последней точки для общих барьеров.
func PrepareMission(config MissionConfig, systemID uint8) (PreparedMission, error) {
	if _, err := NewCoverageGrid(config.Area, config.CellSizeM); err != nil {
		return PreparedMission{}, err
	}
	if config.RunID == "" || len(config.RunID) > 64 || !coordinates.Finite(config.MinSeparationM) ||
		config.MinSeparationM <= 0 ||
		!coordinates.Finite(config.MaxLegLengthM) || config.MaxLegLengthM < 0 ||
		config.FailoverTimeout <= config.Network.PeerTimeout+config.Network.ElectionMax ||
		config.BarrierTimeout <= config.Route.WaypointTimeout+config.FailoverTimeout {
		return PreparedMission{}, errors.New("invalid mission identity, separation or timing")
	}
	if !coordinates.Finite(config.Origin.LatitudeDeg) || math.Abs(config.Origin.LatitudeDeg) > 85 ||
		!coordinates.Finite(config.Origin.LongitudeDeg) || math.Abs(config.Origin.LongitudeDeg) > 180 {
		return PreparedMission{}, errors.New("invalid mission map origin")
	}
	config.Network.Peers = append([]coordination.Peer(nil), config.Network.Peers...)
	slices.SortFunc(config.Network.Peers, func(a, b coordination.Peer) int { return int(a.SystemID) - int(b.SystemID) })
	config.Launches = append([]Launch(nil), config.Launches...)
	slices.SortFunc(config.Launches, func(a, b Launch) int { return int(a.SystemID) - int(b.SystemID) })
	ids := make([]uint8, len(config.Network.Peers))
	for i, peer := range config.Network.Peers {
		ids[i] = peer.SystemID
	}
	clearance := config.MinSeparationM/2 + config.Route.HorizontalToleranceM
	if config.Navigation.Enabled {
		if err := config.Navigation.Validate(); err != nil {
			return PreparedMission{}, err
		}
		clearance += config.Navigation.ClearanceM
	}
	config.Coverage.BoundaryMarginM = math.Max(config.Coverage.BoundaryMarginM, clearance)
	// Полосы назначаются по фактическому порядку стартов, а не по номеру аппарата.
	ordered := append([]Launch(nil), config.Launches...)
	slices.SortFunc(ordered, func(a, b Launch) int {
		av, bv := a.Position.EastM, b.Position.EastM
		if config.Coverage.Direction == EastWest {
			av, bv = a.Position.NorthM, b.Position.NorthM
		}
		if av < bv {
			return -1
		}
		if av > bv {
			return 1
		}
		return int(a.SystemID) - int(b.SystemID)
	})
	assignedIDs := make([]uint8, len(ordered))
	for i, launch := range ordered {
		assignedIDs[i] = launch.SystemID
	}
	planningCoverage := config.Coverage
	if config.Navigation.Enabled {
		planningCoverage.SwathWidthM -= 2 * config.Route.HorizontalToleranceM
		planningCoverage.LaneSpacingM = math.Min(planningCoverage.LaneSpacingM, planningCoverage.SwathWidthM)
	}
	assignments, err := Plan(config.Area, assignedIDs, planningCoverage)
	if err != nil {
		return PreparedMission{}, err
	}
	if len(config.Launches) != len(ids) {
		return PreparedMission{}, errors.New("one launch per member required")
	}
	length := 0
	for i, a := range assignments {
		if config.MaxLegLengthM > 0 {
			for _, launch := range config.Launches {
				if launch.SystemID == a.SystemID {
					assignments[i].Waypoints, err = subdivideWaypoints(launch.Position, a.Waypoints, config.MaxLegLengthM)
					if err != nil {
						return PreparedMission{}, err
					}
				}
			}
		}
		length = max(length, len(assignments[i].Waypoints))
	}
	config.Network.SystemID, config.Network.Stages = systemID, length+1
	if config.RecoverLanded {
		if len(assignments) != 3 || length < 2 {
			return PreparedMission{}, errors.New("landed recovery requires three vehicles and at least two waypoints")
		}
		config.Network.Stages += 2 * recoveryStageSlots(config, length)
		// Оба соседа должны достичь любой точки средней полосы в исходных пределах полёта.
		for _, assignment := range assignments {
			if assignment.SystemID == assignments[1].SystemID {
				continue
			}
			var launch Point
			for _, l := range config.Launches {
				if l.SystemID == assignment.SystemID {
					launch = l.Position
				}
			}
			points, err := assignments[1].WaypointsFrom(launch)
			if err != nil {
				return PreparedMission{}, err
			}
			check := config.Route
			check.Waypoints = points
			if err := check.Validate(); err != nil {
				return PreparedMission{}, fmt.Errorf("recovery vehicle %d: %w", assignment.SystemID, err)
			}
			if config.Navigation.Enabled {
				area := combinedArea(assignment.Area, assignments[1].Area)
				margin := config.MinSeparationM/2 + config.Route.HorizontalToleranceM
				if _, err := navigation.NewGrid(localBounds(area, launch, margin), config.Navigation); err != nil {
					return PreparedMission{}, fmt.Errorf("recovery vehicle %d navigation: %w", assignment.SystemID, err)
				}
			}
		}
	}
	// Локальный ID не входит в общий отпечаток задания.
	config.Network.ClusterID, config.Network.SystemID = "", 0
	config.Route.Waypoints = nil
	data, err := json.Marshal(config)
	if err != nil {
		return PreparedMission{}, err
	}
	config.Network.ClusterID = fmt.Sprintf("%x", sha256.Sum256(data))
	config.Network.SystemID = systemID
	if err := config.Network.Validate(); err != nil {
		return PreparedMission{}, err
	}
	var prepared PreparedMission
	launches := make(map[uint8]Launch, len(config.Launches))
	for i, launch := range config.Launches {
		if launch.SystemID != ids[i] {
			return PreparedMission{}, errors.New("launch IDs must match network membership")
		}
		launches[launch.SystemID] = launch
	}
	for _, assignment := range assignments {
		launch := launches[assignment.SystemID]
		if launch.SystemID != assignment.SystemID || !inside(launch.Position, assignment.Area, clearance) {
			return PreparedMission{}, fmt.Errorf(
				"vehicle %d: launch must be inside its region with clearance %.2f m",
				assignment.SystemID,
				clearance,
			)
		}
		for _, p := range assignment.Waypoints {
			if !inside(Point{p.NorthM, p.EastM}, assignment.Area, clearance) {
				return PreparedMission{}, fmt.Errorf(
					"vehicle %d: route violates separation clearance",
					assignment.SystemID,
				)
			}
		}
		points, err := assignment.WaypointsFrom(launch.Position)
		if err != nil {
			return PreparedMission{}, err
		}
		if config.Navigation.Enabled {
			boundsMargin := config.MinSeparationM/2 + config.Route.HorizontalToleranceM
			_, err := navigation.NewGrid(navigation.Bounds{
				Min: navigation.Point{
					NorthM: assignment.Area.Min.NorthM - launch.Position.NorthM + boundsMargin,
					EastM:  assignment.Area.Min.EastM - launch.Position.EastM + boundsMargin,
				},
				Max: navigation.Point{
					NorthM: assignment.Area.Max.NorthM - launch.Position.NorthM - boundsMargin,
					EastM:  assignment.Area.Max.EastM - launch.Position.EastM - boundsMargin,
				},
			}, config.Navigation)
			if err != nil {
				return PreparedMission{}, err
			}
		}
		for len(points) < length {
			points = append(points, points[len(points)-1])
		}
		routeConfig := config.Route
		routeConfig.Waypoints = points
		routeConfig.Flight.TargetAltitudeM = config.Coverage.AltitudeM
		if err := routeConfig.Validate(); err != nil {
			return PreparedMission{}, fmt.Errorf("vehicle %d: %w", assignment.SystemID, err)
		}
		origin := &telemetry.Position{LatitudeDeg: config.Origin.LatitudeDeg, LongitudeDeg: config.Origin.LongitudeDeg}
		launchTarget, err := route.TargetsFrom(origin, []route.Waypoint{{NorthM: launch.Position.NorthM,
			EastM: launch.Position.EastM, AltitudeM: config.Coverage.AltitudeM}})
		if err != nil {
			return PreparedMission{}, err
		}
		launchPosition := &telemetry.Position{
			LatitudeDeg:  launchTarget[0].LatitudeDeg,
			LongitudeDeg: launchTarget[0].LongitudeDeg,
		}
		if _, err := route.TargetsFrom(launchPosition, points); err != nil {
			return PreparedMission{}, fmt.Errorf("vehicle %d geographic route: %w", assignment.SystemID, err)
		}
		if assignment.SystemID == systemID {
			prepared = PreparedMission{
				Config:         config,
				Assignment:     assignment,
				Route:          routeConfig,
				ExpectedLaunch: launchTarget[0],
				Assignments:    assignments,
				PrimaryStages:  length + 1,
			}
		}
	}
	return prepared, nil
}

func inside(point Point, area Area, margin float64) bool {
	return coordinates.Finite(point.NorthM) && coordinates.Finite(point.EastM) &&
		point.NorthM >= area.Min.NorthM+margin && point.NorthM <= area.Max.NorthM-margin &&
		point.EastM >= area.Min.EastM+margin && point.EastM <= area.Max.EastM-margin
}

func combinedArea(a, b Area) Area {
	return Area{Min: Point{math.Min(a.Min.NorthM, b.Min.NorthM), math.Min(a.Min.EastM, b.Min.EastM)},
		Max: Point{math.Max(a.Max.NorthM, b.Max.NorthM), math.Max(a.Max.EastM, b.Max.EastM)}}
}

func localBounds(area Area, launch Point, margin float64) navigation.Bounds {
	return navigation.Bounds{
		Min: navigation.Point{
			NorthM: area.Min.NorthM - launch.NorthM + margin,
			EastM:  area.Min.EastM - launch.EastM + margin,
		},
		Max: navigation.Point{
			NorthM: area.Max.NorthM - launch.NorthM - margin,
			EastM:  area.Max.EastM - launch.EastM - margin,
		},
	}
}

func (m PreparedMission) mapPoint(p *telemetry.Position) Point {
	return m.Config.Origin.Project(p)
}

// Project переводит GPS всех участников в одну локальную систему миссии.
func (origin MapOrigin) Project(p *telemetry.Position) Point {
	return Point{NorthM: (p.LatitudeDeg - origin.LatitudeDeg) * coordinates.MetersPerDegree,
		EastM: math.Remainder(p.LongitudeDeg-origin.LongitudeDeg, 360) * coordinates.MetersPerDegree *
			math.Cos(origin.LatitudeDeg*math.Pi/180)}
}
