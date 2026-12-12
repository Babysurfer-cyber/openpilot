#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "comms_definitions.h"

#define STM32H7
#define ENABLE_SPI
#define USB_PID 0xddccU
static uint8_t fake_uid[12];
#define UID_BASE fake_uid
static const uint8_t hw_type = 9U;

static void print(const char *text) { (void)text; }
static void puth(uint8_t byte) { (void)byte; }

#include "drivers/spi.h"

static int tx_length;
static uint8_t tx_first_byte;
static unsigned int can_writes;

void llspi_init(void) {}
void llspi_mosi_dma(uint8_t *address, int length) { (void)address; (void)length; }
void llspi_miso_dma(uint8_t *address, int length) {
  tx_length = length;
  tx_first_byte = address[0];
}
int comms_control_handler(ControlPacket_t *req, uint8_t *resp) { (void)req; (void)resp; return 0; }
int comms_can_read(uint8_t *data, uint32_t max_len) { (void)data; (void)max_len; return 0; }
void comms_endpoint2_write(const uint8_t *data, uint32_t len) { (void)data; (void)len; }
void comms_can_write(const uint8_t *data, uint32_t len) {
  assert(len == 1U && data[0] == 0xa0U);
  can_writes++;
}
static uint16_t spi_append_health_diagnostics(const ControlPacket_t *ctrl, uint8_t *response, uint16_t response_len) {
  (void)ctrl;
  (void)response;
  return response_len;
}

static void send_header(uint8_t sync, bool checksum_ok) {
  const uint8_t header[] = {sync, 3U, 1U, 0U, 0U, 0U, (uint8_t)(SPI_CHECKSUM_START ^ sync ^ 3U ^ 1U)};
  memcpy(spi_buf_rx, header, sizeof(header));
  if (!checksum_ok) {
    spi_buf_rx[6] ^= 1U;
  }
  spi_rx_done();
}

static void send_payload(bool checksum_ok) {
  spi_buf_rx[SPI_HEADER_SIZE] = 0xa0U;
  spi_buf_rx[SPI_HEADER_SIZE + 1U] = SPI_CHECKSUM_START ^ 0xa0U ^ (checksum_ok ? 0U : 1U);
  spi_rx_done();
  spi_tx_done(false);
}

static void test_spi_counters(void) {
  spi_init();

  // Preserve the legacy accounting even on a successful version query.
  memcpy(spi_buf_rx, "VERSION", 7U);
  spi_rx_done();
  assert(tx_first_byte == 'V' && tx_length == 25);
  assert(spi_diagnostics.version_queries == 1U && spi_checksum_error_count == 1U);
  spi_tx_done(false);

  send_header(0U, true);
  assert(tx_first_byte == SPI_NACK && spi_diagnostics.header_sync_failures == 1U);
  assert(spi_checksum_error_count == 1U);
  spi_tx_done(false);

  send_header(SPI_SYNC_BYTE, false);
  assert(tx_first_byte == SPI_NACK && spi_diagnostics.header_checksum_failures == 1U);
  assert(spi_diagnostics.header_nacks == 2U && spi_checksum_error_count == 2U);
  spi_tx_done(false);

  send_header(SPI_SYNC_BYTE, true);
  assert(tx_first_byte == SPI_HACK);
  spi_tx_done(false);
  send_payload(false);
  assert(tx_first_byte == SPI_NACK && spi_diagnostics.data_checksum_failures == 1U);
  assert(can_writes == 0U && spi_checksum_error_count == 3U);

  send_header(SPI_SYNC_BYTE, true);
  spi_tx_done(false);
  send_payload(true);
  assert(tx_first_byte == SPI_NACK && spi_diagnostics.can_backpressure_nacks == 1U);
  assert(spi_diagnostics.data_nacks == 2U && spi_checksum_error_count == 3U);

  can_tx_comms_resume_spi();
  send_header(SPI_SYNC_BYTE, true);
  spi_tx_done(false);
  send_payload(true);
  assert(tx_first_byte == SPI_DACK && tx_length == 4 && can_writes == 1U);
  assert(spi_diagnostics.headers == 5U && spi_diagnostics.data_packets == 3U);
  assert(spi_checksum_error_count == 3U);

  send_header(SPI_SYNC_BYTE, true);
  spi_rx_done();  // An unexpected RX callback before the header acknowledgment finishes.
  assert(tx_first_byte == SPI_NACK && spi_diagnostics.unexpected_rx_states == 1U && spi_checksum_error_count == 4U);
  spi_tx_done(false);
  spi_tx_done(false);
  assert(spi_diagnostics.unexpected_tx_states == 1U);

  spi_checksum_error_count = UINT16_MAX;
  send_header(SPI_SYNC_BYTE, false);
  assert(spi_checksum_error_count == UINT16_MAX);
  assert(spi_diagnostics.header_checksum_failures == 2U);
}

static void test_can_transitions(void) {
  uint32_t entries = 0U;
  uint32_t exits = 0U;
  assert(record_can_state_transition(&entries, &exits, false, true));
  for (unsigned int i = 0; i < 33U; ++i) {
    assert(!record_can_state_transition(&entries, &exits, true, true));
  }
  assert(entries == 1U && exits == 0U);
  assert(record_can_state_transition(&entries, &exits, true, false));
  assert(!record_can_state_transition(&entries, &exits, false, false));
  assert(record_can_state_transition(&entries, &exits, false, true));
  assert(entries == 2U && exits == 1U);
}

int main(void) {
  test_spi_counters();
  test_can_transitions();
  return 0;
}
