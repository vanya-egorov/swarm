package coverageMap

import (
	"math"
	"reflect"
	"testing"
)

func TestMeasuredCoverageDoesNotFillBetweenSamples(t *testing.T) {
	g, err := NewCoverageGrid(Area{Max: Point{NorthM: 2, EastM: 5}}, 1)
	if err != nil {
		t.Fatal(err)
	}
	g.Observe(Point{NorthM: 1, EastM: 1}, 2)
	g.Observe(Point{NorthM: 1, EastM: 4}, 2)
	before := g.Summary()
	if before.CoveredCells != 8 || before.CoveredAreaM2 != 8 || !reflect.DeepEqual(before.MissingCells, []int{2, 7}) {
		t.Fatalf("gap between samples was filled: %+v", before)
	}
	g.Observe(Point{NorthM: 1, EastM: 4}, 2)
	g.Observe(Point{NorthM: math.NaN()}, 2)
	if !reflect.DeepEqual(before, g.Summary()) {
		t.Fatal("duplicate or invalid observation changed coverage")
	}
	other, _ := NewCoverageGrid(g.Area, 1)
	other.Observe(Point{NorthM: 1, EastM: 2.5}, 2)
	g.Merge(other.Bits)
	if got := g.Summary(); got.CoveredCells != 10 || got.Percent != 100 {
		t.Fatalf("union did not cover the gap: %+v", got)
	}
}

func TestCoverageCountsWholeCellsAndClippedEdges(t *testing.T) {
	g, _ := NewCoverageGrid(Area{Max: Point{NorthM: 1.5, EastM: 1.5}}, 1)
	g.Observe(Point{NorthM: 1, EastM: 1}, 1)
	if got := g.Summary(); got.CoveredCells != 1 || got.CoveredAreaM2 != .25 {
		t.Fatalf("partial cell counted or clipped cell lost: %+v", got)
	}
	for _, size := range []float64{0, -1, math.NaN(), math.Inf(1), .0001} {
		if _, err := NewCoverageGrid(g.Area, size); err == nil {
			t.Fatalf("accepted invalid/oversized grid: %v", size)
		}
	}
}
