/* What Blood cannot express: the vector table, the context switch, timed or cache-off code, and the
   tables that the bootloader and the radio library read. */

.option norvc

/* --- Traps ---
   Every trap saves the whole context on the stack of its thread, and runs cb_iram_trap on the
   interrupt stack. That returns the stack pointer of the thread to resume. Interrupts do not nest. */

.section .vectors, "ax"
.balign 256
_vectors:
  .rept 32
  j _trap
  .endr

.option rvc
.macro frame op
  \op ra, 0(sp)
  \op t0, 4(sp)
  \op t1, 8(sp)
  \op t2, 12(sp)
  \op s0, 16(sp)
  \op s1, 20(sp)
  \op a0, 24(sp)
  \op a1, 28(sp)
  \op a2, 32(sp)
  \op a3, 36(sp)
  \op a4, 40(sp)
  \op a5, 44(sp)
  \op a6, 48(sp)
  \op a7, 52(sp)
  \op s2, 56(sp)
  \op s3, 60(sp)
  \op s4, 64(sp)
  \op s5, 68(sp)
  \op s6, 72(sp)
  \op s7, 76(sp)
  \op s8, 80(sp)
  \op s9, 84(sp)
  \op s10, 88(sp)
  \op s11, 92(sp)
  \op t3, 96(sp)
  \op t4, 100(sp)
  \op t5, 104(sp)
  \op t6, 108(sp)
.endm

_trap:
  /* An exception other than ecall is fatal, and its stack may be the cause. */
  csrw mscratch, t0
  csrr t0, mcause
  bltz t0, 1f
  addi t0, t0, -11
  bnez t0, _fatal
1:
  csrr t0, mscratch
  addi sp, sp, -128
  frame sw
  csrr t0, mepc
  csrr t1, mstatus
  /* An interrupt between the two instructions of hw_idle must not be followed by the wait. */
  la t2, _idle_wfi
  bne t0, t2, 1f
  addi t0, t0, 4
1:
  sw t0, 112(sp)
  sw t1, 116(sp)
  mv a0, sp
  csrr a1, mcause
  la sp, _isr_stack_top
  call cb_iram_trap
  mv sp, a0
  lw t0, 112(sp)
  lw t1, 116(sp)
  csrw mepc, t0
  csrw mstatus, t1
  frame lw
  addi sp, sp, 128
  mret

/* Reports the exception on the console and restarts the chip. */
_fatal:
  la sp, _isr_stack_top
  la a0, 1f
  csrr a1, mcause
  csrr a2, mepc
  mv a3, ra
  call ets_printf
  li a0, 20000
  call ets_delay_us
  call software_reset
2:
  j 2b
.pushsection .data
1: .asciz "\nfatal: cause %d pc %x ra %x\n"
.popsection

/* Enables interrupts and waits for one. Returns with interrupts enabled. */
.globl hw_idle
hw_idle:
  csrsi mstatus, 8
.option push
.option norvc
_idle_wfi:
  wfi
.option pop
  ret

/* u32 hw_flash(f, a, b, c): calls a ROM flash function with interrupts and the cache off. */
.globl hw_flash
hw_flash:
  addi sp, sp, -32
  sw ra, 28(sp)
  sw s0, 24(sp)
  sw s1, 20(sp)
  sw a0, 0(sp)
  sw a1, 4(sp)
  sw a2, 8(sp)
  sw a3, 12(sp)
  csrrci s0, mstatus, 8
  call Cache_Suspend_ICache
  mv s1, a0
  lw t0, 0(sp)
  lw a0, 4(sp)
  lw a1, 8(sp)
  lw a2, 12(sp)
  jalr t0
  sw a0, 0(sp)
  mv a0, s1
  call Cache_Resume_ICache
  andi s0, s0, 8
  csrs mstatus, s0
  lw a0, 0(sp)
  lw s1, 20(sp)
  lw s0, 24(sp)
  lw ra, 28(sp)
  addi sp, sp, 32
  ret

/* void hw_led(grb << 8): sends 24 bits to the WS2812 on GPIO2. XL-2121RGBC timing at 160 MHz: high for
   250 ns (at most 300 ns) or 850 ns, in a 1.25 us bit. Interrupts are off for the 30 us. */
.globl hw_led
hw_led:
  li a1, 0x60004000
  li a2, 1 << 2
  li a3, 24
  li a4, 200
  csrwi 0x7e0, 1
  csrwi 0x7e1, 1
  csrrci a5, mstatus, 8
1:
  li t1, 136
  bltz a0, 2f
  li t1, 38
2:
  csrr t0, 0x7e2
  sw a2, 8(a1)
3:
  csrr t2, 0x7e2
  sub t2, t2, t0
  bltu t2, t1, 3b
  sw a2, 12(a1)
4:
  csrr t2, 0x7e2
  sub t2, t2, t0
  bltu t2, a4, 4b
  slli a0, a0, 1
  addi a3, a3, -1
  bnez a3, 1b
  andi a5, a5, 8
  csrs mstatus, a5
  ret

/* Log output of the radio library. */
.globl phy_printf, coexist_printf, sprintf, puts
phy_printf:
coexist_printf:
sprintf:
puts:
  li a0, 0
  ret

/* --- Startup --- */

.section .text.start, "ax"
.globl _start
_start:
  csrci mstatus, 8
.option push
.option norelax
  la gp, __global_pointer$
.option pop
  la sp, _stack_top
  la t0, _vectors + 1
  csrw mtvec, t0
  la a0, _bss_start
  la a1, _bss_end
1:
  sw zero, 0(a0)
  addi a0, a0, 4
  bltu a0, a1, 1b
  la a0, _state
  call cb_app

/* --- Memory --- */

.bss
.balign 8
.globl _kernel, _rx, _tx, _phy_cal, _phy_regs
_kernel: .space 640
_rx: .space 8192
_tx: .space 288
.balign 4
_phy_cal: .space 1904
_phy_regs: .space 84
.globl _state
.balign 8
_state: .space 40960

/* --- Tables --- */

/* esp_app_desc_t, which espflash and the bootloader look for at the start of the read-only data. */
.section .flash.appdesc, "a"
  .word 0xABCD5432, 0, 0, 0
1: .asciz "4.0.0"
  .space 32 - (. - 1b)
1: .asciz "crimpdeq-blood"
  .space 32 - (. - 1b)
  .space 32
1: .asciz "5.5.1"
  .space 32 - (. - 1b)
  .space 32
  .half 0, 0xFFFF
  .byte 16, 0, 0, 0
  .space 72

.section .rodata.tables, "a"
.balign 4

/* The operating system interface of the BLE controller, version 0x1000B, in the order of the
   `osi_funcs_s` of esp-radio. */
.globl _osi
_osi:
  .word 0xFADEBEAD, 0x0001000B
  .word cb_int_alloc, cb_fatal, cb_int_set, cb_iram_int_off, cb_iram_int_on, cb_yield
  .word cb_yield, cb_sem_new, cb_free, cb_sem_take_isr, cb_sem_give_isr, cb_sem_take
  .word cb_sem_give, cb_fatal, cb_fatal, cb_fatal, cb_fatal, cb_queue_new
  .word cb_free, cb_queue_send, cb_queue_send_isr, cb_queue_recv, cb_queue_recv_isr, cb_task_new
  .word cb_fatal, cb_in_isr, 0, cb_malloc, cb_malloc, cb_free
  .word cb_mac, cb_nop, cb_rand, cb_lp_to_hus, cb_hus_to_lp, cb_sleep_check
  .word cb_sleep_1, cb_sleep_2, cb_nop, cb_nop, cb_wake_3, cb_nop
  .word coex_core_ble_conn_dyn_prio_get, cb_zero, cb_nop, cb_nop, cb_zero, cb_zero
  .word cb_zero, cb_zero, cb_fatal, cb_bt_off, cb_bt_on, ets_backup_dma_copy
  .word cb_zero, ets_delay_us, cb_rom_ready, cb_wake_request, cb_nop, cb_time
  .word cb_fatal

.globl _vhci
_vhci: .word cb_hci_sent, cb_hci_received

/* RF settings of the module: transmit power limits per rate, then feature flags. */
.globl _phy_init
_phy_init:
  .byte 0, 0, 0x50, 0x50, 0x50, 0x4C, 0x4C, 0x48, 0x4C, 0x48, 0x48, 0x44, 0x4A, 0x46, 0x46, 0x42
  .byte 0, 0, 0
  .fill 51, 1, 0xFF
  .fill 41, 1, 0
  .byte 0x74
  .fill 16, 1, 0

/* esp_bt_controller_config_t: BLE only, modem sleep on the main crystal, +9 dBm. */
.section .data
.balign 4
.globl _bt_config
_bt_config:
  .word 0x5A5AA5A5, 0x02509280
  .half 8192           /* controller_task_stack_size */
  .byte 23, 0, 1, 6    /* controller_task_prio, run_cpu, bluetooth_mode, ble_max_act */
  .byte 1, 0, 0, 0     /* sleep_mode, sleep_clock, ble_st_acl_tx_buf_nb, ble_hw_cca_check */
  .balign 2
  .half 30             /* ble_adv_dup_filt_max */
  .byte 0, 0, 0, 1     /* coex_param_en, ce_len_type, coex_use_hooks, hci_tl_type */
  .balign 4
  .word 0              /* hci_tl_funcs */
  .byte 0, 0, 11       /* txant_dft, rxant_dft, txpwr_dft */
  .balign 4
  .word 1              /* cfg_mask */
  .byte 0, 0           /* scan_duplicate_mode, scan_duplicate_type */
  .half 100, 0         /* normal_adv_size, mesh_adv_size */
  .byte 0              /* coex_phy_coded_tx_rx_time_limit */
  .balign 4
  .word 0x01010000     /* hw_target_code */
  .byte 5, 0, 75       /* slave_ce_len_min, hw_recorrect_en, cca_thresh */
  .balign 2
  .half 0, 0           /* scan_backoff_upperlimitmax, dup_list_refresh_period */
  .byte 1, 0, 0, 0, 0  /* ble_50_feat_supp, ble_cca_mode, ble_data_lenth_zero_aux, chan_ass_en, ping_en */
  .byte 0, 0           /* ble_llcp_disc_flag, run_in_flash */
  .byte 1, 1, 0        /* dtm_en, enc_en, qa_test */
  .byte 1, 1, 1, 1     /* connect_en, scan_en, ble_aa_check, adv_en */
