/* Sizes for the Arduino build. A Skipper running as the bus manager listens
 * to and sends to many modules, so it gets more PDOs than a module needs. */
#define SB_MAX_PDO 16
#define SB_MAX_ENTRIES 32
