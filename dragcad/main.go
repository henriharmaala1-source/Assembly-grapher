// Drag CAD: draw a shape, test it in a real CFD solver, all in one program.
package main

import (
	"archive/tar"
	"bufio"
	"bytes"
	"crypto/rand"
	"embed"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"io/fs"
	"net"
	"net/http"
	"os"
	"path/filepath"
	"runtime"
	"sync"
	"time"

	"dragcad/foam"

	"github.com/ulikunitz/xz"
)

//go:embed web/dist
var web embed.FS

type app struct {
	mu     sync.Mutex
	home   string
	bin    string
	setup  string // what is being prepared, empty when ready
	bad    string
	job    *foam.Job
	key    string
	seen   time.Time
	window bool
}

func dataDir() string {
	if d := os.Getenv("DRAGCAD_HOME"); d != "" {
		return d
	}
	d, e := os.UserCacheDir()
	if e != nil {
		d = os.TempDir()
	}
	return filepath.Join(d, "DragCAD")
}

// unpack puts the solver programs next to the user's data the first time the program runs.
func (a *app) unpack() {
	done := func(dir string, e error) {
		a.mu.Lock()
		defer a.mu.Unlock()
		a.setup = ""
		if e != nil {
			a.bad = "The solver could not be unpacked: " + e.Error()
		} else {
			a.bin = dir
		}
	}
	if d := os.Getenv("DRAGCAD_SOLVER"); d != "" {
		done(d, nil)
		return
	}
	if len(pack) == 0 {
		done("", errors.New("this build has no solver inside"))
		return
	}
	dir := filepath.Join(a.home, "solver-"+packID)
	if _, e := os.Stat(filepath.Join(dir, "ready")); e == nil {
		done(dir, nil)
		return
	}
	tmp := dir + ".part"
	e := func() error {
		if e := os.RemoveAll(tmp); e != nil {
			return e
		}
		all := bytes.NewReader(pack)
		x, e := xz.NewReader(all)
		if e != nil {
			return e
		}
		for z := tar.NewReader(x); ; {
			f, e := z.Next()
			if e == io.EOF {
				break
			}
			if e != nil {
				return e
			}
			if f.Typeflag != tar.TypeReg || !filepath.IsLocal(filepath.FromSlash(f.Name)) {
				continue
			}
			p := filepath.Join(tmp, filepath.FromSlash(f.Name))
			a.mu.Lock()
			a.setup = fmt.Sprintf("Unpacking the solver, first start only (%d %%)", 100-100*all.Len()/len(pack))
			a.mu.Unlock()
			if e := os.MkdirAll(filepath.Dir(p), 0755); e != nil {
				return e
			}
			w, e := os.Create(p)
			if e == nil {
				_, e = io.Copy(w, z)
				if c := w.Close(); e == nil {
					e = c
				}
			}
			if e != nil {
				return e
			}
		}
		if e := os.WriteFile(filepath.Join(tmp, "ready"), nil, 0644); e != nil {
			return e
		}
		os.RemoveAll(dir)
		return os.Rename(tmp, dir)
	}()
	done(dir, e)
}

func fail(w http.ResponseWriter, code int, e error) {
	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(code)
	json.NewEncoder(w).Encode(map[string]string{"error": e.Error()})
}

func (a *app) routes(port int) http.Handler {
	m := http.NewServeMux()
	sub, _ := fs.Sub(web, "web/dist")
	page, _ := fs.ReadFile(sub, "index.html")
	files := http.FileServer(http.FS(sub))
	m.HandleFunc("/", func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == "/" {
			w.Header().Set("Content-Type", "text/html; charset=utf-8")
			w.Write(bytes.Replace(page, []byte("{{KEY}}"), []byte(a.key), 1))
			return
		}
		files.ServeHTTP(w, r)
	})
	api := func(p string, f func(w http.ResponseWriter, r *http.Request)) {
		m.HandleFunc("/api/"+p, func(w http.ResponseWriter, r *http.Request) {
			if r.Header.Get("X-Key") != a.key { // other web pages open on this computer must not be able to drive the program
				fail(w, 403, errors.New("wrong key"))
				return
			}
			a.mu.Lock()
			a.seen = time.Now()
			a.mu.Unlock()
			f(w, r)
		})
	}
	api("status", func(w http.ResponseWriter, r *http.Request) {
		a.mu.Lock()
		s := struct {
			foam.Status
			Setup string `json:"setup"`
			Bad   string `json:"bad"`
			Ready bool   `json:"ready"`
			Cores int    `json:"cores"`
		}{Status: foam.Status{Stage: "idle"}, Setup: a.setup, Bad: a.bad, Ready: a.bin != "", Cores: runtime.NumCPU()}
		j := a.job
		a.mu.Unlock()
		if j != nil {
			s.Status = j.Status()
		}
		w.Header().Set("Content-Type", "application/json")
		json.NewEncoder(w).Encode(s)
	})
	api("run", func(w http.ResponseWriter, r *http.Request) {
		var q struct {
			foam.Config
			Parts []foam.Part `json:"parts"`
		}
		if e := json.NewDecoder(http.MaxBytesReader(w, r.Body, 1<<29)).Decode(&q); e != nil {
			fail(w, 400, e)
			return
		}
		a.mu.Lock()
		old, bin := a.job, a.bin
		a.mu.Unlock()
		if bin == "" {
			fail(w, 409, errors.New("the solver is not ready yet"))
			return
		}
		if old != nil {
			old.Stop()
			<-old.Done
		}
		q.Config.Dir = filepath.Join(a.home, "run")
		j, e := foam.Start(q.Parts, q.Config, bin)
		if e != nil {
			fail(w, 400, e)
			return
		}
		a.mu.Lock()
		a.job = j
		a.mu.Unlock()
		w.Write([]byte("{}"))
	})
	api("stop", func(w http.ResponseWriter, r *http.Request) {
		a.mu.Lock()
		j := a.job
		a.mu.Unlock()
		if j != nil {
			j.Stop()
		}
		w.Write([]byte("{}"))
	})
	api("result", func(w http.ResponseWriter, r *http.Request) {
		a.mu.Lock()
		j := a.job
		a.mu.Unlock()
		if j == nil {
			fail(w, 404, errors.New("no run yet"))
			return
		}
		s, e := j.Result(r.URL.Query().Get("kind"))
		if e != nil {
			fail(w, 404, e)
			return
		}
		w.Header().Set("Content-Type", "application/octet-stream")
		b := bufio.NewWriterSize(w, 1<<20)
		s.Write(b)
		b.Flush()
	})
	api("project", func(w http.ResponseWriter, r *http.Request) { // the drawing is kept between starts
		p := filepath.Join(a.home, "last.dragcad")
		if r.Method == "POST" {
			b, e := io.ReadAll(http.MaxBytesReader(w, r.Body, 1<<28))
			if e == nil {
				if e = os.WriteFile(p+".new", b, 0644); e == nil {
					e = os.Rename(p+".new", p)
				}
			}
			if e != nil {
				fail(w, 500, e)
				return
			}
			w.Write([]byte("{}"))
			return
		}
		b, e := os.ReadFile(p)
		if e != nil {
			b = []byte("null")
		}
		w.Write(b)
	})
	host := fmt.Sprintf("127.0.0.1:%d", port)
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.Host != host {
			http.Error(w, "wrong address", 403)
			return
		}
		w.Header().Set("Cache-Control", "no-store")
		m.ServeHTTP(w, r)
	})
}

func main() {
	b := make([]byte, 16)
	rand.Read(b)
	a := &app{home: dataDir(), key: hex.EncodeToString(b), setup: "Starting", seen: time.Now()}
	if e := os.MkdirAll(a.home, 0755); e != nil {
		message("Drag CAD could not make its folder:\n" + e.Error())
		return
	}
	go a.unpack()
	addr := "127.0.0.1:0"
	if p := os.Getenv("DRAGCAD_PORT"); p != "" {
		addr = "127.0.0.1:" + p
	}
	l, e := net.Listen("tcp", addr)
	if e != nil {
		message("Drag CAD could not start:\n" + e.Error())
		return
	}
	port := l.Addr().(*net.TCPAddr).Port
	url := fmt.Sprintf("http://127.0.0.1:%d/", port)
	go http.Serve(l, a.routes(port))
	if os.Getenv("DRAGCAD_HEADLESS") != "" {
		fmt.Println(url)
		select {}
	}
	if !openWindow(url, a.home) { // no web view on this computer: use the normal browser, and end when its page is closed
		openBrowser(url)
		for {
			time.Sleep(5 * time.Second)
			a.mu.Lock()
			idle := time.Since(a.seen) > 90*time.Second
			a.mu.Unlock()
			if idle {
				break
			}
		}
	}
	a.mu.Lock()
	j := a.job
	a.mu.Unlock()
	if j != nil {
		j.Stop()
		select {
		case <-j.Done:
		case <-time.After(3 * time.Second):
		}
	}
}
