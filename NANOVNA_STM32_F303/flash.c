#define FLASH_SR_ERRORS (FLASH_SR_PGERR | FLASH_SR_WRPERR)
#define FLASH_SR_CLEAR  (FLASH_SR_ERRORS | FLASH_SR_EOP)

static inline uint32_t flash_wait_for_last_operation(void)
{
  while (FLASH->SR & FLASH_SR_BSY) {
    //WWDG->CR = WWDG_CR_T;
  }
  return FLASH->SR;
}

static inline void flash_unlock(void)
{
  if (FLASH->CR & FLASH_CR_LOCK) {
    FLASH->KEYR = FLASH_KEY1;
    FLASH->KEYR = FLASH_KEY2;
  }
}

static inline void flash_lock(void)
{
  FLASH->CR |= FLASH_CR_LOCK;
}

static int flash_erase_page0(uint32_t page_address)
{
  flash_wait_for_last_operation();
  FLASH->SR = FLASH_SR_CLEAR;
  FLASH->CR |= FLASH_CR_PER;
  FLASH->AR = page_address;
  FLASH->CR |= FLASH_CR_STRT;
  uint32_t sr = flash_wait_for_last_operation();
  FLASH->CR &= ~FLASH_CR_PER;
  FLASH->SR = FLASH_SR_CLEAR;
  return (sr & FLASH_SR_ERRORS) ? -1 : 0;
}

static int flash_erase_pages_unlocked(uint32_t page_address, uint32_t size)
{
  uint32_t end = page_address + size;
  for (; page_address < end; page_address += FLASH_PAGESIZE) {
    if (flash_erase_page0(page_address) != 0)
      return -1;
  }
  return 0;
}

int flash_erase_pages(uint32_t page_address, uint32_t size)
{
  flash_unlock();
  int err = flash_erase_pages_unlocked(page_address, size);
  flash_lock();
  return err;
}

int flash_program_half_word_buffer(uint16_t* dst, uint16_t *data, uint16_t size)
{
  flash_unlock();
  int err = flash_erase_pages_unlocked((uint32_t)dst, size);
  if (err == 0) {
    __IO uint16_t* p = dst;
    for (uint32_t i = 0; i < size / sizeof(uint16_t); i++) {
      flash_wait_for_last_operation();
      FLASH->SR = FLASH_SR_CLEAR;
      FLASH->CR |= FLASH_CR_PG;
      p[i] = data[i];
      uint32_t sr = flash_wait_for_last_operation();
      FLASH->CR &= ~FLASH_CR_PG;
      FLASH->SR = FLASH_SR_CLEAR;
      if (sr & FLASH_SR_ERRORS) {
        err = -1;
        break;
      }
    }
  }
  flash_lock();
  return err;
}
