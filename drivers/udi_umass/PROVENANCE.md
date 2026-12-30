# udi_umass provenance

Original code for this port (BSD 2-clause).  Written from the USB Mass
Storage Class Bulk-Only Transport specification, revision 1.0 (usb.org):
CBW/CSW formats (5.1, 5.2), GET MAX LUN and Bulk-Only Mass Storage Reset
(3.1, 3.2), the host's handling of the thirteen cases and of a STALLed
data or status stage (6.6, 6.7), reset recovery (5.3.4).  SCSI opcodes
and fixed-format sense data from SPC/SBC.  No code was copied from any
other driver.

The read-only allowlist (cdb_allowed) is this port's own, made for the
user's rule on the EeePC's USB stick (USB_DESIGN.md §8.1).
