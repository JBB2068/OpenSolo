SUMMARY = "This is a python implementation of the MAVLink protocol. "
HOMEPAGE = "http://qgroundcontrol.org/mavlink/"

LICENSE = "LGPLv3"
LIC_FILES_CHKSUM = "file://README.txt;md5=2fc3900b33c4131645987a81bfe6a55f"

SRCREV = "${AUTOREV}"
# MAVLink2-capable pymavlink 2.4.37 (runs on Python 2.7), dialects from ArduPilot mavlink ed44169
SRC_URI = "git://github.com/JBB2068/mavlink-solo.git;protocol=https;branch=mavlink2"

PV = "${SRCPV}"
S = "${WORKDIR}/git/pymavlink"

inherit setuptools

# avoid "error: option --single-version-externally-managed not recognized"
DISTUTILS_INSTALL_ARGS = "--root=${D} \
    --prefix=${prefix} \
    --install-lib=${PYTHON_SITEPACKAGES_DIR} \
    --install-data=${datadir}"

# The dialects are committed pre-generated: the generator needs python-future,
# which the build host's python-native does not have.
export NOGEN = "1"

# do_install edits the .py files after compiling them, which makes every .pyc out of date.
# The first import on the vehicle would then compile the dialects again: that takes 65 MB,
# and a controller with little free memory runs out.
do_install_append() {
    ${STAGING_BINDIR_NATIVE}/python-native/python -m compileall -q -f \
        -d ${PYTHON_SITEPACKAGES_DIR}/pymavlink ${D}${PYTHON_SITEPACKAGES_DIR}/pymavlink
}
