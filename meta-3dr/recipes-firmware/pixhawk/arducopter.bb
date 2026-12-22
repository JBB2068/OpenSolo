SUMMARY = "ArduCopter firmware for cube"

LICENSE = "GPLv3"
LIC_FILES_CHKSUM = "file://${THISDIR}/files/COPYING.txt;md5=d32239bcb673463ab874e80d47fae504"

FILESEXTRAPATHS_prepend := "${THISDIR}/files/:"

SRC_URI += "file://arducopter.apj"
SRC_URI += "file://arducopter_CubeGreen.apj"
SRC_URI += "file://resetParams"
# The Solo's default parameters, built into the firmware files:
#   apj_tool.py --set-file Solo.param arducopter.apj                (CubeSolo)
#   apj_tool.py --set-file SoloGreen.param arducopter_CubeGreen.apj (CubeGreen-solo)
# pixhawk.py keeps the firmware for the Cube that is installed and removes the
# other. The param files are installed for reference.
SRC_URI += "file://Solo.param"
SRC_URI += "file://SoloGreen.param"

FILES_${PN} += "/firmware ${datadir}/arducopter"
firmwaredir = "/firmware"

do_install () {
    install -d ${D}${firmwaredir}
    install -m 0644 ${WORKDIR}/arducopter.apj ${D}${firmwaredir}
    install -m 0644 ${WORKDIR}/arducopter_CubeGreen.apj ${D}${firmwaredir}
    install -m 0644 ${WORKDIR}/resetParams ${D}${firmwaredir}
    install -d ${D}${datadir}/arducopter
    install -m 0644 ${WORKDIR}/Solo.param ${D}${datadir}/arducopter
    install -m 0644 ${WORKDIR}/SoloGreen.param ${D}${datadir}/arducopter
}
