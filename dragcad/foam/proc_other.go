//go:build !windows

package foam

import "os/exec"

func hide(c *exec.Cmd)  {}
func adopt(c *exec.Cmd) {}
