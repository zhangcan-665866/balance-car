/* Reset_Handler in ST startup code replaces the generic GCC CRT entry.
 * newlib calls this hook before iterating over .init_array. */
void _init(void) {}
