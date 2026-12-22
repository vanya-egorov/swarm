// Команда swarm-cloud собирает облако одной миссии до Ctrl+C или SIGTERM.
package main

import (
	"context"
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"log"
	"net"
	"os"
	"os/signal"
	"path/filepath"
	"syscall"

	"github.com/vanya-egorov/swarm/internal/drone/pointcloud"
)

func main() {
	out := flag.String("out", "cloud.ply", "путь к облаку PLY")
	size := flag.Float64("voxel", 0.15, "ребро вокселя, м")
	limit := flag.Int("limit", 1000000, "максимальное число вокселей")
	hits := flag.Uint64("min-hits", 1, "минимум отражений в ячейке")
	ground := flag.Bool("ground", true, "добавлять нижний сонар")
	flag.Parse()
	grid, err := pointcloud.New(*size, *limit)
	if err != nil {
		log.Fatal(err)
	}
	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	if err := collect(ctx, grid, *ground); err != nil {
		log.Fatal(err)
	}
	stop()
	if err := save(grid, *out, *hits); err != nil {
		log.Fatal(err)
	}
}

func collect(ctx context.Context, g *pointcloud.Grid, ground bool) error {
	c, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1), Port: pointcloud.Port})
	if err != nil {
		return err
	}
	defer c.Close()
	cancel := context.AfterFunc(ctx, func() { c.Close() })
	defer cancel()
	log.Printf("Приём на %s, для экспорта нажмите Ctrl+C", c.LocalAddr())
	buf := make([]byte, 65535)
	mode, runID := "", ""
	counts := map[uint8]int{}
	terrain := map[uint8]int{}
	rejected := 0
	for {
		n, _, err := c.ReadFromUDP(buf)
		if err != nil {
			if errors.Is(err, net.ErrClosed) && ctx.Err() != nil {
				break
			}
			return err
		}
		var p pointcloud.Packet
		if json.Unmarshal(buf[:n], &p) != nil || p.RunID == "" ||
			(p.Mode != "mavlink" && p.Mode != "webots") ||
			(mode != "" && (p.Mode != mode || p.RunID != runID)) ||
			g.Add(p.Frame, ground) != nil {
			rejected++
			if rejected == 1 {
				log.Print("Отклонён пакет. Проверьте режим, сеанс и порядок кадров.")
			}
			continue
		}
		mode, runID = p.Mode, p.RunID
		id := p.Frame.SystemID
		if counts[id] == 0 {
			log.Printf("Первый кадр SystemID=%d (%s)", id, mode)
		}
		counts[id]++
		if len(p.Frame.TerrainMM) > 0 {
			terrain[id]++
		}
	}
	log.Printf("Миссия %s, кадры нижнего лидара %v", runID, terrain)
	log.Printf("Кадры по бортам %v, отклонено пакетов %d, отражений сверх лимита %d", counts, rejected, g.RejectedHits)
	return nil
}

// Сначала полностью записываем временный файл рядом с целевым.
func save(g *pointcloud.Grid, path string, hits uint64) error {
	f, err := os.CreateTemp(filepath.Dir(path), ".cloud-*")
	if err != nil {
		return err
	}
	defer os.Remove(f.Name())
	count, writeErr := g.WritePLY(f, hits)
	if err := errors.Join(writeErr, f.Close()); err != nil {
		return err
	}
	if err := os.Rename(f.Name(), path); err != nil {
		return err
	}
	fmt.Printf("Сохранено %d точек в %s\n", count, path)
	return nil
}
