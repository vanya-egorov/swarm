package coverageMap

import (
	"encoding/json"
	"errors"
	"math"
	"os"
	"time"

	"github.com/vanya-egorov/swarm/internal/drone/coordinates"
	"github.com/vanya-egorov/swarm/internal/drone/coordination"
)

// MaxCoverageCells ограничивает bitmap так, чтобы полный heartbeat помещался в UDP-пакет.
const MaxCoverageCells = 4096

// CoverageGrid учитывает только целиком обследованные клетки. Между измерениями
// положения покрытие не интерполируется; повторные посещения не увеличивают площадь.
type CoverageGrid struct {
	Area      Area
	CellSizeM float64
	Width     int
	Height    int
	Bits      []byte
}

// NewCoverageGrid создаёт одинаковую на всех агентах ограниченную сетку общей карты.
func NewCoverageGrid(area Area, cellSizeM float64) (*CoverageGrid, error) {
	if err := area.Validate(); err != nil {
		return nil, err
	}
	if !coordinates.Finite(cellSizeM) || cellSizeM <= 0 {
		return nil, errors.New("coverage cell size must be finite and positive")
	}
	w := math.Ceil((area.Max.EastM - area.Min.EastM) / cellSizeM)
	h := math.Ceil((area.Max.NorthM - area.Min.NorthM) / cellSizeM)
	if !coordinates.Finite(w*h) || w < 1 || h < 1 || w*h > MaxCoverageCells {
		return nil, errors.New("coverage accounting exceeds 4096 cells; increase CellSizeM")
	}
	return &CoverageGrid{Area: area, CellSizeM: cellSizeM, Width: int(w), Height: int(h),
		Bits: make([]byte, (int(w*h)+7)/8)}, nil
}

func (g *CoverageGrid) cell(i int) Area {
	minPoint := Point{g.Area.Min.NorthM + float64(i/g.Width)*g.CellSizeM,
		g.Area.Min.EastM + float64(i%g.Width)*g.CellSizeM}
	return Area{Min: minPoint, Max: Point{math.Min(minPoint.NorthM+g.CellSizeM, g.Area.Max.NorthM),
		math.Min(minPoint.EastM+g.CellSizeM, g.Area.Max.EastM)}}
}

// Observe отмечает полные клетки внутри квадратного пятна одного измеренного положения.
func (g *CoverageGrid) Observe(p Point, swathWidthM float64) {
	if !coordinates.Finite(swathWidthM) || swathWidthM <= 0 ||
		!coordinates.Finite(p.NorthM) || !coordinates.Finite(p.EastM) {
		return
	}
	half := swathWidthM / 2
	const epsilon = 1e-6 // Погрешность преобразования WGS84 в метры у точной границы пятна.
	for i := range g.Width * g.Height {
		c := g.cell(i)
		if c.Min.NorthM >= p.NorthM-half-epsilon && c.Max.NorthM <= p.NorthM+half+epsilon &&
			c.Min.EastM >= p.EastM-half-epsilon && c.Max.EastM <= p.EastM+half+epsilon {
			g.Bits[i/8] |= 1 << (i % 8)
		}
	}
}

// Merge объединяет подтверждённые наблюдения, включая последнее состояние потерянного участника.
func (g *CoverageGrid) Merge(bits []byte) {
	if len(bits) != len(g.Bits) {
		return
	}
	for i, value := range bits {
		g.Bits[i] |= value
	}
}

// CoverageSummary сохраняет сетку, площадь и явный список непокрытых клеток для проверки результата.
type CoverageSummary struct {
	Area                       Area
	CellSizeM                  float64
	Width, Height              int
	TotalCells, CoveredCells   int
	TotalAreaM2, CoveredAreaM2 float64
	Percent                    float64
	MissingCells               []int
	Bits                       []byte
}

// Summary вычисляет площадь по размерам клеток, учитывая обрезанные края прямоугольника.
func (g *CoverageGrid) Summary() CoverageSummary {
	s := CoverageSummary{Area: g.Area, CellSizeM: g.CellSizeM, Width: g.Width, Height: g.Height,
		TotalCells: g.Width * g.Height, Bits: append([]byte(nil), g.Bits...), MissingCells: []int{},
		TotalAreaM2: (g.Area.Max.NorthM - g.Area.Min.NorthM) * (g.Area.Max.EastM - g.Area.Min.EastM)}
	for i := range s.TotalCells {
		if g.Bits[i/8]&(1<<(i%8)) == 0 {
			s.MissingCells = append(s.MissingCells, i)
			continue
		}
		c := g.cell(i)
		s.CoveredCells++
		s.CoveredAreaM2 += (c.Max.NorthM - c.Min.NorthM) * (c.Max.EastM - c.Min.EastM)
	}
	s.Percent = 100 * s.CoveredAreaM2 / s.TotalAreaM2
	return s
}

// CoverageReport отделяет измеренное покрытие от выполнения маршрута и сохраняет план дообследования.
type CoverageReport struct {
	SchemaVersion  int
	UpdatedAt      time.Time
	LeaderID       uint8
	Quorum         bool
	Error          string
	Vehicles       []coordination.PeerState
	RunID          string
	SystemID       uint8
	Complete       bool
	Summary        CoverageSummary
	ByVehicle      map[uint8]CoverageSummary
	Recovery       *RecoveryPlan
	BeforeRecovery *CoverageSummary
}

func writeCoverageReport(path string, report CoverageReport) error {
	data, err := json.MarshalIndent(report, "", "  ")
	if err != nil {
		return err
	}
	// Каталог уже создан для маркера полёта; незавершённый файл не заменяет прошлый отчёт.
	if err := os.WriteFile(path+".tmp", append(data, '\n'), 0600); err != nil {
		return err
	}
	return os.Rename(path+".tmp", path)
}
