# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Turn build.sh's sorted object declarations into a makefile. The fields are
#   cc      object  source   command
#   driver  object  objects  (its one *_init_info stays global)
#   group   object  objects  (every *_init_info stays global)
# An object is rebuilt when its source, a header or its recipe changes. The
# recipe is kept next to it in a .cmd file.

function paths(list,    n, i, part, result) {
	n = split(list, part, " ")
	for (i = 1; i <= n; i++)
		result = result " " out "/" part[i]
	return result
}

# Rewrite the .cmd file only if the recipe is new.
function recipe(target, text,    file, old) {
	file = target ".cmd"
	if ((getline old < file) <= 0 || old != text) {
		close(file)
		print text > file
	}
	close(file)
	return file
}

BEGIN {
	FS = "\t"
	ld = prefix "ld " ldflags
	nm = prefix "nm"
	objcopy = prefix "objcopy"
	print ".DELETE_ON_ERROR:\n.SUFFIXES:\nall:"
}

$2 in seen {
	print "build.sh: " $2 " is declared twice with different recipes:\n  " \
	    seen[$2] "\n  " $3 " " $4 > "/dev/stderr"
	failed = 1
	exit 1
}

{
	seen[$2] = $3 " " $4
	target = out "/" $2
}

$1 == "cc" {
	# Name the target for the list of headers. ccache with a base directory
	# writes a relative path there, which make does not take for this object.
	flags = "-MMD -MP -MT " target
	printf "%s: %s %s\n", target, $3, recipe(target, $4 " " flags)
	printf "\t%s %s -c -o $@ %s 2>$@.log || { cat $@.log >&2; exit 1; }\n", $4, flags, $3
	print "-include " substr(target, 1, length(target) - 1) "d"
	logs = logs " " target ".log"
}

$1 != "cc" {
	printf "%s:%s %s\n", target, paths($3), recipe(target, $1 " " $3)
	print "\t" ld " -r -o $@ $(filter %.o,$^)"
	if ($1 == "driver") {
		printf "\tii=$$(%s $@ | awk '$$2 ~ /^[DRB]$$/ && $$3 ~ /_init_info$$/ {print $$3}'); ", nm
		printf "[ \"$$(echo \"$$ii\" | grep -c .)\" = 1 ] || "
		printf "{ echo \"$@: want one *_init_info, got: $$ii\" >&2; exit 1; }; "
		printf "%s -G \"$$ii\" $@\n", objcopy
	} else
		printf "\t%s --wildcard --keep-global-symbol='*_init_info' $@\n", objcopy
}

# Objects in p/ are only parts of others. Each image gets its own USB bus driver.
$2 ~ /^o\// && $2 !~ /^o\/drv_usbd(_rndis)?\.o$/ { objects = objects " " $2 }

END {
	if (failed)
		exit 1
	n = split(images, image, " ")
	for (i = 1; i <= n; i++) {
		base = out "/" image[i]
		all = objects " o/drv_usbd" (image[i] == "mk-rndis" ? "_rndis" : "") ".o"
		print "all: " base ".bin"
		printf "%s.elf:%s %s %s\n", base, paths(all), script, recipe(base ".elf", ldflags all)
		printf "\t%s -nostdlib -z max-page-size=4096 --no-warn-rwx-segments " \
		    "-T %s -o $@ $(filter %%.o,$^)\n", ld, script
		printf "\tif %s -u $@ | grep .; then echo 'undefined symbols' >&2; exit 1; fi\n", nm
		printf "%s.bin: %s.elf\n\t%s -O binary $< $@\n", base, base, objcopy
	}
	# Announce each image on every run, with the warnings in its objects.
	print "all:\n\tcat" logs " > " out "/warnings.log"
	for (i = 1; i <= n; i++) {
		base = out "/" image[i] ".bin"
		printf "\techo \"built %s ($$(stat -c %%s %s) bytes); " \
		    "warnings: $$(grep -c 'warning:' %s/warnings.log)\"\n", base, base, out
	}
}
