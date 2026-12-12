#ifndef DISK_H
#define DISK_H
#include <stdint.h>
#include <stdbool.h>

#define DISK_BLOCKS     0x208000UL   /* as the PIC32 bootloader: a ~1 GB FAT32 volume */

void disk_read(uint32_t lba, uint8_t *buf);          /* one 512-byte sector */
void disk_write(uint32_t lba, const uint8_t *buf);   /* one 512-byte sector: UF2 blocks go to flash */
bool disk_upload_started(void);
bool disk_upload_finished(uint32_t now_ms);           /* complete, and the PC has stopped writing */
void disk_tick_ms(uint32_t now_ms);

#endif
