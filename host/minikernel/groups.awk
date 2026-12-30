# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Turn the archs, variants and targets lines of groups/*/coverage into make
# rules, one word each, with ~ for a blank (the Makefile turns them back):
#   .PHONY:~check-edu-rv64
#   check-edu-rv64:~boot-rv64-edu~boot-rv64-edu.narrow
# A mistake that would drop a test stops make.

function bad(text) {
	text = "$(error " file ": " text ")"
	gsub(/ /, "~", text)
	print text
}

function flush(    a, t, i, arch, suffix, boots, names) {
	if (group == "")
		return
	if (group !~ /^[a-z0-9][a-z0-9-]*$/ || length(group) > 31 || group ~ /-(rv64|arm64)$/)
		bad("bad group name")
	if (split(archs, arch, " ") == 0)
		bad("no archs line")
	for (a = split(archs, arch, " "); a > 0; a--) {
		if (arch[a] !~ /^(x86_64|rv64|arm64)$/)
			bad("unknown architecture " arch[a])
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
	file = FILENAME
	n = split(file, path, "/")
	group = path[n - 1]
	archs = variants = targets = ""
}
{ sub(/#.*/, ""); key = $1; $1 = "" }
key == "archs" { archs = $0 }
key == "variants" { variants = $0 }
key == "targets" { targets = targets $0 }
END { flush() }
