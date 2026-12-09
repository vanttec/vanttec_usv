Add files located in the ``files`` directory to the path specified on their first commented line.

Some configuration instructions and scripts are also detailed in this directory.

To specify udev rules for renaming holybro telemetry radios, reference the `99-dev.rules` file

To specify udev rules for renaming the SBG imu, run the `setup_imu_udev.sh` script in the ``imu`` directory

To change the gs-usb CAN adapter name to can_vtec, run the `setup_can_rename.sh` script in the ``can`` directory

To start the CAN functionality automatically at boot, install the `usv-can`
systemd service once per device with:

    sudo bash can/install_can_service.sh

Manage it afterwards with the usual `systemctl start/stop/restart usv-can`.
