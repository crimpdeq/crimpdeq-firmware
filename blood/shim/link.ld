/* Memory layout of the image. The internal RAM is mapped twice, for code at 0x4038_0000 and for data at
   0x3FC8_0000. The flash is mapped twice too, for code at 0x4200_0000 and for data at 0x3C00_0000. */

ENTRY(_start)

/* The ROM keeps its data above 0x3FCD_E710. The second stage bootloader runs above 0x3FCC_E400: nothing
   loads there, but .bss, the heap and the stacks can use it. */
RAM_SIZE = 0x5E710;
LOAD_SIZE = 0x4E400;
MAIN_STACK = 12K;
ISR_STACK = 6K;

MEMORY {
  IRAM (rwx) : ORIGIN = 0x40380000, LENGTH = 0x5E710
  DRAM (rw)  : ORIGIN = 0x3FC80000, LENGTH = 0x5E710
  /* The 0x20 bytes are the headers of the image: flash maps in 64 KiB pages at equal offsets. */
  IROM (rx)  : ORIGIN = 0x42000020, LENGTH = 0x7FFFE0
  DROM (r)   : ORIGIN = 0x3C000020, LENGTH = 0x7FFFE0
}

SECTIONS {
  .iram : {
    KEEP(*(.vectors))
    *(.iram1 .iram1.* .phyiram .phyiram.* .high_perf_code_iram* .isr_iram* .conn_iram* .sleep_iram*)
    *(.coexiram.* .coexsleepiram*)
    . = ALIGN(16);
    _iram_end = .;
  } > IRAM

  .iram_shadow (NOLOAD) : { . += SIZEOF(.iram); } > DRAM

  .data : ALIGN(16) {
    *(.data .data.* .sdata .sdata.* .dram1 .dram1.*)
    . = ALIGN(16);
    _data_end = .;
  } > DRAM

  .bss (NOLOAD) : ALIGN(16) {
    _bss_start = .;
    *(.bss .bss.* .sbss .sbss.* .dynsbss .share.mem COMMON)
    . = ALIGN(16);
    _bss_end = .;
    _heap = .;
  } > DRAM

  .flash.appdesc : { KEEP(*(.flash.appdesc)) } > DROM
  .rodata : ALIGN(4) {
    *(.rodata .rodata.* .srodata .srodata.* .rodata_wlog_*)
    . = ALIGN(16);
    _rodata_end = .;
  } > DROM

  .text ALIGN(0x42000000 + _rodata_end - 0x3C000000, 0x10000) + 0x20 : {
    *(.text.start)
    *(.text .text.*)
  } > IROM

  /DISCARD/ : { *(.eh_frame .eh_frame.* .comment .note* .riscv.attributes) }
}

/* The CPU state in light sleep, above the stack: the hardware that saves it only reaches the RAM from
   0x3FCC_0000 on. */
_retention = ORIGIN(DRAM) + RAM_SIZE - 0x6E0;
_stack_top = _retention;
ASSERT(_retention >= 0x3FCC0000 && _retention % 16 == 0, "The hardware does not reach the retention memory")
_isr_stack_top = _stack_top - MAIN_STACK;
_heap_end = _isr_stack_top - ISR_STACK;
__global_pointer$ = ADDR(.data) + 0x800;

ASSERT(_data_end <= ORIGIN(DRAM) + LOAD_SIZE, "The loaded data overlaps the bootloader")
ASSERT(_heap_end - _heap >= 72K, "The heap is too small")
