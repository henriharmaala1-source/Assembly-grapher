package foam

import (
	"bufio"
	"bytes"
	"context"
	"errors"
	"fmt"
	"math"
	"os"
	"os/exec"
	"path/filepath"
	"regexp"
	"runtime"
	"strconv"
	"strings"
	"sync"
	"time"
)

// Force is drag area (force / dynamic pressure) in mm2 for the whole shape.
type Force struct {
	Drag  float64 `json:"drag"`
	Press float64 `json:"press"`
	Fric  float64 `json:"fric"`
	Lift  float64 `json:"lift"`
}
type Status struct {
	Stage   string       `json:"stage"` // mesh, solve, done, error, idle
	Note    string       `json:"note"`
	Frac    float64      `json:"frac"`
	Cells   int          `json:"cells"`
	Step    int          `json:"step"`
	Hist    [][2]float64 `json:"hist"`
	Parts   []Force      `json:"parts"`
	Total   Force        `json:"total"`
	Wander  float64      `json:"wander"` // spread of the drag over the last steps, share of the drag
	Secs    float64      `json:"secs"`
	Sym     int          `json:"sym"`
	Err     string       `json:"err"`
	Picture int          `json:"picture"` // step of the newest flow picture
}
type Job struct {
	mu     sync.Mutex
	st     Status
	cfg    Config
	plan   *plan
	bin    string
	cancel context.CancelFunc
	t0     time.Time
	Done   chan struct{}
}

func (j *Job) Status() Status {
	j.mu.Lock()
	defer j.mu.Unlock()
	s := j.st
	if s.Stage == "mesh" || s.Stage == "solve" {
		s.Secs = time.Since(j.t0).Seconds()
	}
	return s
}
func (j *Job) set(f func(*Status)) { j.mu.Lock(); f(&j.st); j.mu.Unlock() }
func (j *Job) Stop()               { j.cancel() }

// Start checks the shape and begins a run in the background. bin is the folder with the solver programs.
func Start(parts []Part, c Config, bin string) (*Job, error) {
	if len(parts) == 0 {
		return nil, errors.New("there is nothing to test yet: add a shape first")
	}
	if !(c.Speed > 0) {
		return nil, errors.New("the air speed must be above zero")
	}
	for i := range parts {
		parts[i].Unpack()
		_, v, _, _ := parts[i].measure()
		if len(parts[i].Tri) == 0 || v <= 0 {
			return nil, fmt.Errorf("%s has no volume", parts[i].Name)
		}
		if n := parts[i].openEdges(); n > len(parts[i].Tri)/200 {
			return nil, fmt.Errorf("%s is not a closed shape (%d open edges), so the solver cannot tell inside from outside", parts[i].Name, n)
		}
	}
	if c.Cores <= 0 {
		c.Cores = max(1, min(16, runtime.NumCPU()))
	}
	c.Fine = max(0, min(2, c.Fine))
	if e := os.RemoveAll(c.Dir); e != nil {
		return nil, e
	}
	p := newPlan(parts, c)
	if e := p.mesh(parts, c); e != nil {
		return nil, e
	}
	if e := p.numerics(c, 1, 1, true); e != nil {
		return nil, e
	}
	ctx, cancel := context.WithCancel(context.Background())
	j := &Job{cfg: c, plan: p, bin: bin, cancel: cancel, t0: time.Now(), Done: make(chan struct{}), st: Status{Stage: "mesh", Note: "Starting", Sym: int(p.mult), Parts: make([]Force, len(parts))}}
	go func() {
		defer close(j.Done)
		e := j.run(ctx)
		j.set(func(s *Status) {
			s.Secs = time.Since(j.t0).Seconds()
			if e != nil {
				s.Stage, s.Err = "error", e.Error()
				if ctx.Err() != nil {
					s.Err = "Stopped"
				}
			} else {
				s.Stage, s.Frac = "done", 1
			}
		})
		cancel()
	}()
	return j, nil
}

// exec starts n copies of a solver program that talk through shared memory, and calls line for the first copy's output.
func (j *Job) exec(ctx context.Context, prog string, n int, line func(string)) error {
	ctx, stop := context.WithCancel(ctx)
	defer stop()
	name := fmt.Sprintf("dragcad%d_%d", os.Getpid(), time.Now().UnixNano())
	var tail []string
	var first error
	lf, _ := os.Create(filepath.Join(j.cfg.Dir, "log."+prog))
	defer lf.Close()
	var mu sync.Mutex
	var wg sync.WaitGroup
	exe := filepath.Join(j.bin, "bin", prog+".exe")
	for r := 0; r < n; r++ {
		args := []string{"-case", filepath.ToSlash(j.cfg.Dir)}
		if prog == "snappyHexMesh" {
			args = append(args, "-overwrite")
		}
		if n > 1 {
			args = append(args, "-parallel")
		}
		cmd := exec.CommandContext(ctx, exe, args...)
		if w := os.Getenv("DRAGCAD_WINE"); w != "" {
			cmd = exec.CommandContext(ctx, w, append([]string{exe}, args...)...)
		}
		cmd.Env = append(os.Environ(), "WM_PROJECT_DIR="+filepath.ToSlash(j.bin), "WM_PROJECT=OpenFOAM", "WM_PROJECT_VERSION=v2512", "FOAM_SIGFPE=false", "FOAM_SETNAN=false", "MPI_BUFFER_SIZE=20000000", "MINIMPI_NAME="+name, "MINIMPI_SIZE="+strconv.Itoa(n), "MINIMPI_RANK="+strconv.Itoa(r), "PATH="+filepath.Join(j.bin, "bin")+string(os.PathListSeparator)+os.Getenv("PATH"))
		hide(cmd)
		pr, pw, e := os.Pipe()
		if e != nil {
			return e
		}
		cmd.Stdout, cmd.Stderr = pw, pw
		if e = cmd.Start(); e != nil {
			pw.Close()
			pr.Close()
			return fmt.Errorf("could not start %s: %w", prog, e)
		}
		adopt(cmd)
		pw.Close()
		wg.Add(1)
		go func(r int) {
			defer wg.Done()
			sc := bufio.NewScanner(pr)
			sc.Buffer(make([]byte, 1<<16), 1<<22)
			for sc.Scan() {
				t := strings.TrimRight(sc.Text(), "\r")
				mu.Lock()
				if tail = append(tail, t); len(tail) > 60 {
					tail = tail[1:]
				}
				mu.Unlock()
				if r == 0 {
					fmt.Fprintln(lf, t)
					if line != nil {
						line(t)
					}
				}
			}
			pr.Close()
			if e := cmd.Wait(); e != nil {
				mu.Lock()
				if first == nil {
					first = e
				}
				mu.Unlock()
				stop() // one lost process would leave the others waiting for ever
			}
		}(r)
	}
	wg.Wait()
	if first != nil {
		os.WriteFile(filepath.Join(j.cfg.Dir, "error.txt"), []byte(strings.Join(tail, "\n")), 0644)
		msg := ""
		for i, t := range tail {
			if strings.Contains(t, "FATAL") {
				msg = strings.TrimSpace(strings.Join(tail[i:min(len(tail), i+4)], " "))
				break
			}
		}
		return fmt.Errorf("%s stopped early (%v). %s", prog, first, msg)
	}
	return nil
}

var cellsRe = regexp.MustCompile(`cells[: ]+(\d+)`)

func (j *Job) run(ctx context.Context) error {
	c, p := j.cfg, j.plan
	n := c.Cores
	if e := j.exec(ctx, "blockMesh", 1, nil); e != nil {
		return e
	}
	dirs := []string{c.Dir}
	if n > 1 {
		if e := j.exec(ctx, "decomposePar", 1, nil); e != nil {
			return e
		}
		dirs = nil
		for i := 0; i < n; i++ {
			dirs = append(dirs, filepath.Join(c.Dir, fmt.Sprintf("processor%d", i)))
		}
	}
	steps := []struct {
		k, n string
		f    float64
	}{{"Surface refinement iteration", "Refining the grid at the skin", .08}, {"Shell refinement iteration", "Refining the grid around the shape", .14}, {"Morphing phase", "Fitting the grid to the surface", .2}, {"Shrinking and layer addition phase", "Growing thin layers on the skin", .3}, {"Finished meshing", "Grid ready", .4}}
	e := j.exec(ctx, "snappyHexMesh", n, func(t string) {
		for _, s := range steps {
			if strings.Contains(t, s.k) {
				j.set(func(q *Status) { q.Note, q.Frac = s.n, s.f })
			}
		}
		if strings.Contains(t, "mesh :") {
			if m := cellsRe.FindStringSubmatch(t); m != nil {
				j.set(func(q *Status) { q.Cells, _ = strconv.Atoi(m[1]) })
			}
		}
	})
	if e != nil {
		return e
	}
	if e = p.fields(c, dirs); e != nil {
		return e
	}
	const calm = 40
	tick := func(t string) {
		if strings.HasPrefix(t, "Time = ") {
			k, _ := strconv.Atoi(strings.TrimSpace(strings.TrimPrefix(t, "Time = ")))
			j.set(func(q *Status) {
				q.Stage, q.Note, q.Step, q.Frac = "solve", "Air is flowing", k, .4+.6*float64(k)/float64(p.its)
			})
		}
	}
	if e = p.numerics(c, calm, 1, true); e != nil {
		return e
	}
	if e = j.exec(ctx, "simpleFoam", n, tick); e != nil {
		return e
	}
	const every = 40
	if e = p.numerics(c, p.its, every, false); e != nil {
		return e
	}
	sub, stop := context.WithCancel(ctx)
	defer stop()
	settled := false
	e = j.exec(sub, "simpleFoam", n, func(t string) {
		tick(t)
		if strings.HasPrefix(t, "ExecutionTime") {
			if j.read(every); j.settled(every) {
				settled = true
				stop()
			}
		}
	})
	if e != nil && !settled {
		return e
	}
	j.read(every)
	return nil
}

// settled: drag moved less than 0.3 % over the last 80 steps, and a picture of this state exists.
func (j *Job) settled(every int) bool {
	j.mu.Lock()
	defer j.mu.Unlock()
	h := j.st.Hist
	if len(h) < 120 || int(h[len(h)-1][0])%every != 1 {
		return false
	}
	return j.st.Wander < .003
}

// read collects the force files (first process writes them as the run goes on).
func (j *Job) read(every int) {
	p := j.plan
	a := j.cfg.Alpha * math.Pi / 180
	q := .5 * Rho * j.cfg.Speed * j.cfg.Speed * 1e-6
	var tot map[int]float64
	parts := make([]Force, len(p.names))
	var sum Force
	for i, n := range p.names {
		m, _ := filepath.Glob(filepath.Join(j.cfg.Dir, "postProcessing", "f_"+n, "*", "force.dat"))
		if len(m) == 0 {
			return
		}
		b, e := os.ReadFile(m[len(m)-1])
		if e != nil {
			return
		}
		var rows [][]float64
		for _, l := range bytes.Split(b, []byte("\n")) {
			if len(l) == 0 || l[0] == '#' {
				continue
			}
			var r []float64
			for _, w := range strings.Fields(strings.NewReplacer("(", " ", ")", " ").Replace(string(l))) {
				v, e := strconv.ParseFloat(w, 64)
				if e != nil {
					break
				}
				r = append(r, v)
			}
			if len(r) >= 10 {
				rows = append(rows, r)
			}
		}
		if len(rows) == 0 {
			return
		}
		if tot == nil {
			tot = map[int]float64{}
		}
		along := func(r []float64, k int) float64 { return p.mult * (r[k]*math.Cos(a) + r[k+2]*math.Sin(a)) / q }
		last := max(0, len(rows)-60)
		for k, r := range rows {
			tot[int(r[0])] += along(r, 1)
			if k >= last {
				w := 1 / float64(len(rows)-last)
				parts[i].Drag += w * along(r, 1)
				parts[i].Press += w * along(r, 4)
				parts[i].Fric += w * along(r, 7)
				if !p.symZ {
					parts[i].Lift += w * p.mult * (r[3]*math.Cos(a) - r[1]*math.Sin(a)) / q
				}
			}
		}
		sum.Drag += parts[i].Drag
		sum.Press += parts[i].Press
		sum.Fric += parts[i].Fric
		sum.Lift += parts[i].Lift
	}
	var h [][2]float64
	for t := 1; t <= p.its; t++ {
		if v, ok := tot[t]; ok {
			h = append(h, [2]float64{float64(t), v})
		}
	}
	lo, hi := math.Inf(1), math.Inf(-1)
	for _, v := range h[max(0, len(h)-80):] {
		lo, hi = math.Min(lo, v[1]), math.Max(hi, v[1])
	}
	pic, _ := filepath.Glob(filepath.Join(j.cfg.Dir, "postProcessing", "cut", "*", "top.vtk"))
	last := 0
	for _, f := range pic {
		if k, _ := strconv.Atoi(filepath.Base(filepath.Dir(f))); k > last {
			last = k
		}
	}
	j.set(func(s *Status) {
		s.Hist, s.Parts, s.Total, s.Picture = h, parts, sum, last
		s.Wander = (hi - lo) / math.Max(math.Abs(sum.Drag), 1e-9)
	})
}
