package coverageMap

import (
	"errors"
	"math"

	"github.com/vanya-egorov/swarm/internal/drone/route"
)

// subdivideWaypoints preserves the original path and caps each horizontal leg.
func subdivideWaypoints(start Point, points []route.Waypoint, maxLeg float64) ([]route.Waypoint, error) {
	var result []route.Waypoint
	for _, target := range points {
		steps := math.Max(1, math.Ceil(math.Hypot(target.NorthM-start.NorthM, target.EastM-start.EastM)/maxLeg))
		if math.IsInf(steps, 0) || math.IsNaN(steps) || steps > float64(route.MaxRouteWaypoints-len(result)) {
			return nil, errors.New("coverage route: too many waypoints after subdivision")
		}
		for step := 1; step <= int(steps); step++ {
			point := target
			if step < int(steps) {
				fraction := float64(step) / steps
				point.NorthM = start.NorthM + (target.NorthM-start.NorthM)*fraction
				point.EastM = start.EastM + (target.EastM-start.EastM)*fraction
			}
			result = append(result, point)
		}
		start = Point{target.NorthM, target.EastM}
	}
	return result, nil
}

func recoveryStageSlots(config MissionConfig, primaryPoints int) int {
	if config.MaxLegLengthM == 0 {
		return primaryPoints + 1
	}
	// Each worker may need to cross the area to enter the middle strip and return.
	diagonal := math.Hypot(config.Area.Max.NorthM-config.Area.Min.NorthM,
		config.Area.Max.EastM-config.Area.Min.EastM)
	return primaryPoints + 2*int(math.Ceil(diagonal/config.MaxLegLengthM)) + 2
}
