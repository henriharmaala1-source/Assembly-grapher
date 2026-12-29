package main

import (
	"os/exec"
	"path/filepath"
	"syscall"
	"unsafe"

	webview2 "github.com/jchv/go-webview2"
)

func openWindow(url, home string) (ok bool) {
	defer func() {
		if recover() != nil {
			ok = false
		}
	}()
	w := webview2.NewWithOptions(webview2.WebViewOptions{AutoFocus: true, DataPath: filepath.Join(home, "webview"), WindowOptions: webview2.WindowOptions{Title: "Drag CAD", Width: 1400, Height: 900, IconId: 2, Center: true}})
	if w == nil {
		return false
	}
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
