USB Mass Storage class from STM32Cube_FW_H7 V1.13.0
(`Middlewares/ST/STM32_USB_Device_Library/Class/MSC`), kept here out of CubeMX's reach.

One local change, marked `fc-firmware:` in `usbd_msc.c`: the class handle is static instead of
coming from `USBD_malloc()`, whose buffer in `usbd_conf.c` is sized for the CDC class only.
