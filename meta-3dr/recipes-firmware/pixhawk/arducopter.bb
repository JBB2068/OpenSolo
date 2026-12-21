SUMMARY = "ArduCopter firmware for cube"

LICENSE = "GPLv3"
LIC_FILES_CHKSUM = "file://${THISDIR}/files/COPYING.txt;md5=d32239bcb673463ab874e80d47fae504"

FILESEXTRAPATHS_prepend := "${THISDIR}/files/:"

SRC_URI += "file://arducopter.apj"
SRC_URI += "file://resetParams"
# The Solo's default parameters. arducopter.apj (CubeSolo) has Solo.param built in:
#   apj_tool.py --set-file Solo.param arducopter.apj
# SoloGreen.param is the same for a CubeGreen-solo build. Installed for reference.
SRC_URI += "file://Solo.param"
SRC_URI += "file://SoloGreen.param"

FILES_${PN} += "/firmware ${datadir}/arducopter"
firmwaredir = "/firmware"

do_install () {
    install -d ${D}${firmwaredir}
    install -m 0644 ${WORKDIR}/arducopter.apj ${D}${firmwaredir}
    install -m 0644 ${WORKDIR}/resetParams ${D}${firmwaredir}
    install -d ${D}${datadir}/arducopter
    install -m 0644 ${WORKDIR}/Solo.param ${D}${datadir}/arducopter
    install -m 0644 ${WORKDIR}/SoloGreen.param ${D}${datadir}/arducopter
}
