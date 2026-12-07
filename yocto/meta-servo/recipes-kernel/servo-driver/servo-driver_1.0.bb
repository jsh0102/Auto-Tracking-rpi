SUMMARY = "MG90 pan/tilt servo PWM driver with emergency stop button"
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

inherit module

FILESEXTRAPATHS:prepend := "${THISDIR}/../../../../kernel/servo:"
SRC_URI = "file://servo.c \
           file://Makefile \
          "
S = "${WORKDIR}"

EXTRA_OEMAKE += "KDIR=${STAGING_KERNEL_DIR}"
