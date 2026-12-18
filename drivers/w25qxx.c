#include "drivers/w25qxx.h"

#define CMD_WRITE_ENABLE 0x06u
#define CMD_READ_SR1     0x05u
#define CMD_READ_DATA    0x03u
#define CMD_PAGE_PROG    0x02u
#define CMD_SECTOR_ERASE 0x20u
#define CMD_JEDEC_ID     0x9Fu
#define CMD_RELEASE_PD   0xABu

#define SR1_BUSY_BIT     0x01u

static hal_status_t write_enable(void)
{
    uint8_t cmd = CMD_WRITE_ENABLE;
    return hal_spi_transfer(HAL_SPI_FLASH, &cmd, NULL, 1u);
}

static void make_addr_hdr(uint8_t hdr[4], uint8_t cmd, uint32_t addr)
{
    hdr[0] = cmd;
    hdr[1] = (uint8_t)((addr >> 16) & 0xFFu);
    hdr[2] = (uint8_t)((addr >> 8) & 0xFFu);
    hdr[3] = (uint8_t)(addr & 0xFFu);
}

hal_status_t w25q_init(w25q_dev_t *dev)
{
    if (dev == NULL) {
        return HAL_ERR_PARAM;
    }
    dev->mfg_id = 0u;
    dev->mem_type = 0u;
    dev->cap_code = 0u;
    dev->capacity_bytes = 0u;
    dev->page_count = 0u;

    uint8_t wake = CMD_RELEASE_PD;
    hal_status_t st = hal_spi_transfer(HAL_SPI_FLASH, &wake, NULL, 1u);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(50u);

    uint8_t cmd = CMD_JEDEC_ID;
    uint8_t id[3] = { 0u, 0u, 0u };
    st = hal_spi_transfer_sg(HAL_SPI_FLASH, &cmd, 1u, NULL, id, sizeof id);
    if (st != HAL_OK) {
        return st;
    }
    dev->mfg_id   = id[0];
    dev->mem_type = id[1];
    dev->cap_code = id[2];
    if (id[0] == 0x00u || id[0] == 0xFFu || id[2] < 0x10u || id[2] > 0x1Cu) {
        return HAL_ERR_DEVICE;
    }
    dev->capacity_bytes = 1u << id[2];
    dev->page_count     = dev->capacity_bytes >> 8;

    int busy = 0;
    return w25q_is_busy(dev, &busy);
}

hal_status_t w25q_is_busy(const w25q_dev_t *dev, int *busy_out)
{
    if (dev == NULL || busy_out == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t cmd = CMD_READ_SR1;
    uint8_t sr1 = 0u;
    hal_status_t st = hal_spi_transfer_sg(HAL_SPI_FLASH, &cmd, 1u, NULL, &sr1, 1u);
    if (st != HAL_OK) {
        return st;
    }
    *busy_out = ((sr1 & SR1_BUSY_BIT) != 0u) ? 1 : 0;
    return HAL_OK;
}

hal_status_t w25q_read(const w25q_dev_t *dev, uint32_t addr, uint8_t *buf, size_t len)
{
    if (dev == NULL || buf == NULL || len == 0u || len > W25Q_PAGE_SIZE) {
        return HAL_ERR_PARAM;
    }
    if (addr > dev->capacity_bytes || len > (dev->capacity_bytes - addr)) {
        return HAL_ERR_PARAM;
    }
    uint8_t hdr[4];
    make_addr_hdr(hdr, CMD_READ_DATA, addr);
    return hal_spi_transfer_sg(HAL_SPI_FLASH, hdr, sizeof hdr, NULL, buf, len);
}

hal_status_t w25q_page_program_start(
    const w25q_dev_t *dev,
    uint32_t addr,
    const uint8_t *data,
    size_t len)
{
    if (dev == NULL || data == NULL || len == 0u || len > W25Q_PAGE_SIZE) {
        return HAL_ERR_PARAM;
    }
    if (((addr & 0xFFu) + len) > W25Q_PAGE_SIZE) {
        return HAL_ERR_PARAM;
    }
    if (addr > dev->capacity_bytes || len > (dev->capacity_bytes - addr)) {
        return HAL_ERR_PARAM;
    }

    int busy = 0;
    hal_status_t st = w25q_is_busy(dev, &busy);
    if (st != HAL_OK) {
        return st;
    }
    if (busy != 0) {
        return HAL_ERR_NOT_READY;
    }

    st = write_enable();
    if (st != HAL_OK) {
        return st;
    }
    uint8_t hdr[4];
    make_addr_hdr(hdr, CMD_PAGE_PROG, addr);
    return hal_spi_transfer_sg(HAL_SPI_FLASH, hdr, sizeof hdr, data, NULL, len);
}

hal_status_t w25q_sector_erase_start(const w25q_dev_t *dev, uint32_t sector_addr)
{
    if (dev == NULL || (sector_addr & (W25Q_SECTOR_SIZE - 1u)) != 0u) {
        return HAL_ERR_PARAM;
    }
    if (sector_addr > dev->capacity_bytes || W25Q_SECTOR_SIZE > (dev->capacity_bytes - sector_addr)) {
        return HAL_ERR_PARAM;
    }

    int busy = 0;
    hal_status_t st = w25q_is_busy(dev, &busy);
    if (st != HAL_OK) {
        return st;
    }
    if (busy != 0) {
        return HAL_ERR_NOT_READY;
    }

    st = write_enable();
    if (st != HAL_OK) {
        return st;
    }
    uint8_t hdr[4];
    make_addr_hdr(hdr, CMD_SECTOR_ERASE, sector_addr);
    return hal_spi_transfer(HAL_SPI_FLASH, hdr, NULL, sizeof hdr);
}
