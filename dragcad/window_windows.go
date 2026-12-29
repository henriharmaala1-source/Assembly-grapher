package main

import (
	"log"
	"os"
	"os/exec"
	"path/filepath"
	"syscall"
	"unsafe"

	webview2 "github.com/jchv/go-webview2"
)

// The web view library ends the whole program when it cannot start. Catch its last words and start again in the normal browser.
type lastWords struct{}

func (lastWords) Write(b []byte) (int, error) {
	if x, e := os.Executable(); e == nil {
		c := exec.Command(x)
		c.Env = append(os.Environ(), "DRAGCAD_BROWSER=1")
		c.Start()
	}
	return len(b), nil
}

func openWindow(url, home string) (ok bool) {
	if os.Getenv("DRAGCAD_BROWSER") != "" {
		return false
	}
	log.SetOutput(lastWords{})
	defer func() {
		if recover() != nil {
			ok = false
		}
	}()
	w := webview2.NewWithOptions(webview2.WebViewOptions{AutoFocus: true, DataPath: filepath.Join(home, "webview"), WindowOptions: webview2.WindowOptions{Title: "Drag CAD", Width: 1400, Height: 900, IconId: 2, Center: true}})
	if w == nil {
		return false
	}
	log.SetOutput(os.Stderr)
	defer w.Destroy()
	w.SetSize(1400, 900, webview2.HintNone)
	w.Navigate(url)
	w.Run()
	return true
}
func openBrowser(url string) { exec.Command("rundll32", "url.dll,FileProtocolHandler", url).Start() }
func message(t string) {
	a, _ := syscall.UTF16PtrFromString(t)
	b, _ := syscall.UTF16PtrFromString("Drag CAD")
	syscall.NewLazyDLL("user32.dll").NewProc("MessageBoxW").Call(0, uintptr(unsafe.Pointer(a)), uintptr(unsafe.Pointer(b)), 0x30)
}
