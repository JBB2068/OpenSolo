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
