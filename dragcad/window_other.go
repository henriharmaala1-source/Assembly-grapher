//go:build !windows

package main

import (
	"fmt"
	"os/exec"
)

func openWindow(url, home string) bool { return false }
func openBrowser(url string)           { fmt.Println(url); exec.Command("xdg-open", url).Start() }
func message(t string)                 { fmt.Println(t) }
