package flight

import (
	"errors"
	"fmt"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coordinates"
)

// MinTargetAltitudeM and MaxTargetAltitudeM bound supported SITL flight targets above home.
const (
	MinTargetAltitudeM = 0.8
	MaxTargetAltitudeM = 8.0
)

// FlightCheckConfig ограничивает высоту, ожидания и длительность пробного полёта SITL.
type FlightCheckConfig struct {
	ReadyTimeout    time.Duration
	StableDuration  time.Duration
	CommandTimeout  time.Duration
	ClimbTimeout    time.Duration
	HoldDuration    time.Duration
	LandingTimeout  time.Duration
	TelemetryMaxAge time.Duration
	TargetAltitudeM float64
	MaxAltitudeM    float64
	MaxDistanceM    float64
}

// DefaultFlightCheckConfig задаёт короткий полёт одного Iris на 1,5 метра.
func DefaultFlightCheckConfig() FlightCheckConfig {
	return FlightCheckConfig{
		ReadyTimeout: 60 * time.Second, StableDuration: 20 * time.Second,
		CommandTimeout: 20 * time.Second, ClimbTimeout: 50 * time.Second,
		HoldDuration: 2 * time.Second, LandingTimeout: 120 * time.Second,
		TelemetryMaxAge: 10 * time.Second, TargetAltitudeM: 1.5,
		MaxAltitudeM: 9, MaxDistanceM: 5,
	}
}

// validate проверяет время и пространственные границы полёта.
func (c FlightCheckConfig) Validate() error {
	if c.ReadyTimeout <= 0 || c.StableDuration < 0 || c.CommandTimeout <= 0 || c.ClimbTimeout <= 0 ||
		c.HoldDuration < 0 || c.LandingTimeout <= 0 || c.TelemetryMaxAge <= 0 {
		return errors.New("invalid flight timing")
	}
	if !coordinates.Finite(c.TargetAltitudeM) || c.TargetAltitudeM < MinTargetAltitudeM || c.TargetAltitudeM > MaxTargetAltitudeM {
		return fmt.Errorf("invalid target altitude: %g m", c.TargetAltitudeM)
	}
	if !coordinates.Finite(c.MaxAltitudeM) || c.MaxAltitudeM <= c.TargetAltitudeM {
		return fmt.Errorf("invalid altitude limit: %g m", c.MaxAltitudeM)
	}
	if !coordinates.Finite(c.MaxDistanceM) || c.MaxDistanceM <= 0 {
		return fmt.Errorf("invalid distance limit: %g m", c.MaxDistanceM)
	}
	return nil
}
