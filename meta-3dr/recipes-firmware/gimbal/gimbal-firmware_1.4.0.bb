SUMMARY = "Axon (Solo gimbal) firmware binary: 1.4.0 speaks MAVLink1 and MAVLink2"

LICENSE = "CLOSED"

FILESEXTRAPATHS_prepend := "${THISDIR}/files/:"

SRC_URI += "file://gimbal_firmware_${PV}.${FILE_EXT}"

firmwaredir = "/firmware"
FILES_${PN} += "${firmwaredir}/"

REPO_NAME = "solo-gimbal"
REPO_TAG = "v${PV}"
# built from JBB2068/solo-gimbal tag v${PV} (GimbalFirmware/build_ccs.ps1, no -SelfRescue)
FILE_EXT = "ax"
FILE_SRC = "gimbal_firmware_${PV}.${FILE_EXT}"
FILE_DST = "gimbal_firmware_${PV}.${FILE_EXT}"

do_install () {
    install -d ${D}${firmwaredir}
    install -m 0644 ${WORKDIR}/gimbal_firmware_${PV}.${FILE_EXT} ${D}${firmwaredir}/
}
