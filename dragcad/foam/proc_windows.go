package foam

import (
	"os/exec"
	"sync"
	"syscall"
	"unsafe"
)

var (
	k32    = syscall.NewLazyDLL("kernel32.dll")
	once   sync.Once
	theJob uintptr
)

func hide(c *exec.Cmd) { // no console windows, and below normal priority so the computer stays usable
	c.SysProcAttr = &syscall.SysProcAttr{HideWindow: true, CreationFlags: 0x08000000 | 0x00004000}
}
func adopt(c *exec.Cmd) { // solver processes end with the program, also if it crashes
	once.Do(func() {
		theJob, _, _ = k32.NewProc("CreateJobObjectW").Call(0, 0)
		var info [144]byte // JOBOBJECT_EXTENDED_LIMIT_INFORMATION, LimitFlags at offset 16
		*(*uint32)(unsafe.Pointer(&info[16])) = 0x2000
		k32.NewProc("SetInformationJobObject").Call(theJob, 9, uintptr(unsafe.Pointer(&info[0])), 144)
	})
	if h, e := syscall.OpenProcess(0x0101, false, uint32(c.Process.Pid)); e == nil {
		k32.NewProc("AssignProcessToJobObject").Call(theJob, uintptr(h))
		syscall.CloseHandle(h)
	}
}
