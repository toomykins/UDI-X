# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Turn the archs, variants and targets lines of groups/*/coverage into make
# rules, one word each, with ~ for a blank (the Makefile turns them back):
#   .PHONY:~check-edu-rv64
#   check-edu-rv64:~boot-rv64-edu~boot-rv64-edu.narrow

function flush(    a, t, i, arch, suffix, boots, names) {
	if (group == "")
		return
	for (a = split(archs, arch, " "); a > 0; a--) {
		suffix = arch[a] == "x86_64" ? "" : "-" arch[a]
		boots = "boot-" arch[a] "-" group
		t = split(variants, names, " ")
		for (i = 1; i <= t; i++)
			boots = boots "~boot-" arch[a] "-" group "." names[i]
		t = split("check check-" group " " targets, names, " ")
		for (i = 1; i <= t; i++) {
			print ".PHONY:~" names[i] suffix
			print names[i] suffix ":~" boots
		}
		print "drop_boots_" arch[a] "+=~" boots
	}
}

FNR == 1 {
	flush()
	n = split(FILENAME, path, "/")
	group = path[n - 1]
	archs = variants = targets = ""
}
{ key = $1; $1 = "" }
key == "archs" { archs = $0 }
key == "variants" { variants = $0 }
key == "targets" { targets = targets $0 }
END { flush() }
