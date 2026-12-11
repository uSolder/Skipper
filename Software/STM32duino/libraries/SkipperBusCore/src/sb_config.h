/* Sizes for the Arduino build. A Skipper running as the bus manager listens
 * to and sends to many modules, so it gets more PDOs than a module needs. */
#define SB_MAX_PDO 16
#define SB_MAX_ENTRIES 32

/* Bus time: a Skipper's receive interrupt runs 114 ns before the sender's
 * "sent" interrupt (measured Skipper to Skipper, 500 kbit/s / 5 Mbit/s). */
#define SB_TIME_RX_OFFSET_NS (-114)

/* Timer callbacks start within a few hundred ns with sb_alarm in RAM. */
#define SB_RAM_CODE __attribute__((section(".RamFunc")))
