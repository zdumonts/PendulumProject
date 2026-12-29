# Parts Used

Parts for the real build. `cart_pole/hardware.py` holds their specs and uses
them to build the default simulation.

## Actuator and frame

| Part | Qty | Specs |
| --- | --- | --- |
| Belt actuator kit | 1 | BulkMan 3D V-Slot NEMA 17 Linear Actuator Bundle, 1000 mm. V-Slot 2040 rail, small gantry plate, 4 Delrin solid V wheels, 30T GT2 drive pulley, smooth idler, 2134 mm GT2 belt, and NEMA 17 76 oz-in motor (1.8 degree step angle, 200 steps per turn). Travel 845 mm, max force 11 N, max speed 10,000 mm/min. Moving kit parts: plate 40 g, wheels 70 g, gantry hardware about 35 g, moving half of the belt about 10 g. |
| Stepper driver | 1 | BIGTREETECH TMC2209 V1.3 with heatsink. 4.75 to 28 V motor supply, 2 A RMS and 2.8 A peak, 1/8 microstep, 0.11 ohm sense resistors. VREF 1.2 V gives about 0.85 A RMS. |
| Microcontroller | 1 | ESP32 DevKit V1, 30-pin, ESP32-WROOM-32, 3.3 V logic. Runs the balance loop at 200 Hz (5 ms period). |
| Angle sensor | 1 | AS5600 breakout with 6 x 2.5 mm diametric magnet. 3.3 V, I2C address 0x36, 12-bit (4096 counts per turn, 0.088 degrees), 150 us sample interval. Module, magnet, connectors, and wire weigh about 9 g. |
| Power supply | 1 | Mean Well GST120A24-P1M desktop adapter. 24 V, 5 A, 120 W, 2.5 x 5.5 mm center-positive plug. |
| DC input jack | 1 | 5.5 x 2.5 mm barrel jack to screw terminals. |
| Fuse | 1 | 5 A inline fuse and holder on the 24 V positive wire. |
| Bulk capacitor | 1 | 220 uF, 50 V electrolytic capacitor across the driver motor supply pins. |
| Limit switches | 2 | KW11-3Z-2 roller lever microswitches, SPDT. Normally closed contact. Firmware soft limit is plus or minus 0.30 m from center. |
| Base board | 1 | Plywood, about 1200 x 300 x 18 mm. |
| Rail mounting hardware | 4 sets | M5 x 10 mm screws with M5 T-nuts. |

## Cart and pendulum

| Part | Qty | Specs |
| --- | --- | --- |
| Pendulum rod | 1 | Carbon fiber tube, 8 mm outside diameter, 6 mm inside diameter, 400 mm long. 34 g/m, so 13.6 g. |
| Tip weight | 1 set | M6 x 50 mm steel hex bolt (12.7 g), three M6 steel hex nuts (2.5 g each), and a 3D-printed tip plug (about 2 g). Tip mass about 22.2 g, centered about 395 mm from the pivot. |
| Pivot bearings | 2 | 608ZZ, 8 x 22 x 7 mm, 12 g each. |
| Pivot axle | 1 set | M8 x 40 mm steel hex bolt and M8 nylon-insert locknut, about 24 g together. |
| 3D-printed cart parts | 1 set | PLA cart deck, pivot block, and AS5600 mount. About 35 g together. |
| Small fasteners | 1 set | M3 screws for the AS5600 and printed brackets, and zip ties for the sensor wire. |
| Wire and connectors | 1 set | 18 AWG red and black wire for 24 V, 22 AWG wire for signals, Dupont jumpers, screw terminal adapters, and a USB data cable for the ESP32. |

The estimated moving cart mass is 247 g and the pendulum mass is 35.8 g.
The pendulum center of mass is about 321 mm from the pivot.

## Sources

- [BulkMan kit](https://bulkman3d.com/product/v-slot-nema-17-linear-actuator)
- [OpenBuilds actuator comparison](https://docs.openbuilds.com/doku.php?id=docs%3Alinear-actuators%3Acomparison)
- [BulkMan 20 mm gantry plate weight](https://bulkman3d.com/product/pl0011-1)
- [Solid V wheel kit weight](https://uge-one.com/product/3d-printer-and-cnc-accessories-parts-solid-rubber-delrin-v-wheel)
- [TMC2209 V1.3 settings and VREF formula](https://bttwiki.com/TMC2209.html)
- [AS5600 data sheet](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5600-datasheet-en.pdf)
- [Mean Well GST120A24-P1M](https://www.meanwell-web.com/en/mean-well-gst120a24-p1m-gst120a24-p1m)
- [ESP32](https://www.espressif.com/en/products/socs/esp32)
- [8 x 6 mm carbon tube weight](https://carbonfiberstore.net/products/cf26-tb-008-tm-005.html)
- [M6 bolt weight](https://www.yaxiio.com/en/tools/bolt-weight-chart/m6)
- [Fastener weight chart](https://kbfasteners.in/blog/nut-bolt-weight-chart)
- [608ZZ bearing weight](https://koyo.jtekt.co.jp/en/products/detail?pno=608%20ZZ)
- [GT2 belt weight](https://www.systeal.com/en/pulleys-and-belts/1386-stepper-motor-timing-belt-gt2.html)
