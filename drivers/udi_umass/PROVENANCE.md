# udi_umass provenance

Original code for this port (BSD 2-clause).  Written from the USB Mass
Storage Class Bulk-Only Transport specification, revision 1.0 (usb.org):
CBW/CSW formats (5.1, 5.2), GET MAX LUN and Bulk-Only Mass Storage Reset
(3.1, 3.2), the host's handling of the thirteen cases and of a STALLed
data or status stage (6.6, 6.7), reset recovery (5.3.4).  SCSI opcodes
and fixed-format sense data from SPC/SBC.  No code was copied from any
other driver.

This port introduced the read-only command allowlist (`cdb_allowed`)
to protect the USB drive used for testing on the Eee PC.
`writable.txt` builds the driver without it, for hosts whose disks are all
scratch images.
