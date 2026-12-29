//go:build pack

package main

import _ "embed"

//go:embed solver.tar.xz
var pack []byte

//go:embed solver.id
var packID string
