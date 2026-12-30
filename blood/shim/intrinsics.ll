; Hardware access for Blood, inlined by the link-time optimizer. Addresses are 32-bit integers on the Blood
; side, and every access through them is volatile.

target datalayout = "e-m:e-p:32:32-i64:64-n32-S128"
target triple = "riscv32-esp-unknown-elf"

define i32 @hw_r32(i32 %a) alwaysinline {
  %p = inttoptr i32 %a to ptr
  %v = load volatile i32, ptr %p, align 4
  ret i32 %v
}
define void @hw_w32(i32 %a, i32 %v) alwaysinline {
  %p = inttoptr i32 %a to ptr
  store volatile i32 %v, ptr %p, align 4
  ret void
}
define i32 @hw_r16(i32 %a) alwaysinline {
  %p = inttoptr i32 %a to ptr
  %v = load volatile i16, ptr %p, align 2
  %x = zext i16 %v to i32
  ret i32 %x
}
define void @hw_w16(i32 %a, i32 %v) alwaysinline {
  %p = inttoptr i32 %a to ptr
  %x = trunc i32 %v to i16
  store volatile i16 %x, ptr %p, align 2
  ret void
}
define i32 @hw_r8(i32 %a) alwaysinline {
  %p = inttoptr i32 %a to ptr
  %v = load volatile i8, ptr %p, align 1
  %x = zext i8 %v to i32
  ret i32 %x
}
define void @hw_w8(i32 %a, i32 %v) alwaysinline {
  %p = inttoptr i32 %a to ptr
  %x = trunc i32 %v to i8
  store volatile i8 %x, ptr %p, align 1
  ret void
}

; --- CPU ---

; Disables interrupts and returns the previous state for hw_irq_restore.
define i32 @hw_irq_off() alwaysinline {
  %v = call i32 asm sideeffect "csrrci $0, mstatus, 8", "=r,~{memory}"()
  %b = and i32 %v, 8
  ret i32 %b
}
define void @hw_irq_restore(i32 %v) alwaysinline {
  call void asm sideeffect "csrs mstatus, $0", "r,~{memory}"(i32 %v)
  ret void
}
; Lets the scheduler run.
define void @hw_switch() alwaysinline {
  call void asm sideeffect "ecall", "~{memory}"()
  ret void
}

; --- Calls of functions known by address ---

define i32 @hw_call(i32 %f, i32 %a) alwaysinline {
  %p = inttoptr i32 %f to ptr
  %r = call i32 %p(i32 %a)
  ret i32 %r
}

; --- Copies between Blood objects and addresses ---

declare void @llvm.memcpy.p0.p0.i32(ptr, ptr, i32, i1)
declare i32 @hw_flash(i32, i32, i32, i32)
declare i32 @esp_rom_spiflash_read(i32, ptr, i32)
declare i32 @esp_rom_spiflash_write(i32, ptr, i32)
declare i32 @esp_rom_spiflash_erase_sector(i32)

define void @hw_load(ptr %p, i32 %a, i32 %n) alwaysinline {
  %q = inttoptr i32 %a to ptr
  call void @llvm.memcpy.p0.p0.i32(ptr %p, ptr %q, i32 %n, i1 true)
  ret void
}
define void @hw_store(i32 %a, ptr %p, i32 %n) alwaysinline {
  %q = inttoptr i32 %a to ptr
  call void @llvm.memcpy.p0.p0.i32(ptr %q, ptr %p, i32 %n, i1 true)
  ret void
}
define void @hw_move(i32 %a, i32 %b, i32 %n) alwaysinline {
  %p = inttoptr i32 %a to ptr
  %q = inttoptr i32 %b to ptr
  call void @llvm.memcpy.p0.p0.i32(ptr %p, ptr %q, i32 %n, i1 true)
  ret void
}

; --- Flash. The buffers are in RAM: the cache is off meanwhile. ---

define i32 @hw_flash_read(i32 %a, ptr %p, i32 %n) alwaysinline {
  %b = ptrtoint ptr %p to i32
  %r = call i32 @hw_flash(i32 ptrtoint (ptr @esp_rom_spiflash_read to i32), i32 %a, i32 %b, i32 %n)
  ret i32 %r
}
define i32 @hw_flash_write(i32 %a, ptr %p, i32 %n) alwaysinline {
  %b = ptrtoint ptr %p to i32
  %r = call i32 @hw_flash(i32 ptrtoint (ptr @esp_rom_spiflash_write to i32), i32 %a, i32 %b, i32 %n)
  ret i32 %r
}
define i32 @hw_flash_erase(i32 %sector) alwaysinline {
  %r = call i32 @hw_flash(i32 ptrtoint (ptr @esp_rom_spiflash_erase_sector to i32), i32 %sector, i32 0, i32 0)
  ret i32 %r
}

; --- Addresses ---
@_kernel = external global i8
define i32 @hw_kernel() alwaysinline {
  ret i32 ptrtoint (ptr @_kernel to i32)
}
@_rx = external global i8
define i32 @hw_rx() alwaysinline {
  ret i32 ptrtoint (ptr @_rx to i32)
}
@_tx = external global i8
define i32 @hw_tx() alwaysinline {
  ret i32 ptrtoint (ptr @_tx to i32)
}
@_phy_cal = external global i8
define i32 @hw_phy_cal() alwaysinline {
  ret i32 ptrtoint (ptr @_phy_cal to i32)
}
@_phy_regs = external global i8
define i32 @hw_phy_regs() alwaysinline {
  ret i32 ptrtoint (ptr @_phy_regs to i32)
}
@_retention = external global i8
define i32 @hw_retention() alwaysinline {
  ret i32 ptrtoint (ptr @_retention to i32)
}
@_osi = external global i8
define i32 @hw_osi() alwaysinline {
  ret i32 ptrtoint (ptr @_osi to i32)
}
@_vhci = external global i8
define i32 @hw_vhci() alwaysinline {
  ret i32 ptrtoint (ptr @_vhci to i32)
}
@_phy_init = external global i8
define i32 @hw_phy_init() alwaysinline {
  ret i32 ptrtoint (ptr @_phy_init to i32)
}
@_bt_config = external global i8
define i32 @hw_bt_config() alwaysinline {
  ret i32 ptrtoint (ptr @_bt_config to i32)
}
@_heap = external global i8
define i32 @hw_heap() alwaysinline {
  ret i32 ptrtoint (ptr @_heap to i32)
}
@_heap_end = external global i8
define i32 @hw_heap_end() alwaysinline {
  ret i32 ptrtoint (ptr @_heap_end to i32)
}
