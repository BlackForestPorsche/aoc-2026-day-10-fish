; Advent of Code 2026 Day 10: Icy Expanse
; Intel 8051 assembly for SDCC sdas8051 + ucsim s51.
;
; Part 1: fewest single-robot steps so every robot reaches its shelter,
;         then the product of the per-region totals.
; Part 2: fewest broadcast moves (one direction to every robot; a robot
;         that would hit a crystal stays put), then the product.
;
; Maps are expected to isolate each robot with exactly one shelter, which
; is true of the official examples. The solver reports ERR if that fails
; or if a map exceeds the XRAM limits below.
;
; XRAM map (64 KiB simulated):
;   0x0000  GRID     2048 bytes, one cell
;   0x0800  CELLX    8 robots * 64 local cells
;   0x0A00  CELLY
;   0x0C00  MOVE     8 robots * 4 dirs * 64 cells
;   0x1400  COMP     2048 component ids
;   0x1C00  P1DIST   64
;   0x1C40  P1Q      64
;   0x1C80  FFSTK    128 * 2
;   0x2000  VISITED  12288  (up to 98304 joint states)
;   0x5000  CURRENT  12288
;   0x8000  NEXT     12288

        .area CODE (ABS)
        .org    0x0000
        ljmp    start

; ---------- IRAM ----------
width           = 0x30
height          = 0x31
nrobots         = 0x32
gx              = 0x33
gy              = 0x34
gidx_l          = 0x35
gidx_h          = 0x36
map_l           = 0x37
map_h           = 0x38
curx            = 0x39
cury            = 0x3A
comp_id         = 0x3B
comp_size       = 0x3C
robot_i         = 0x3D
dir_i           = 0x3E
cell_i          = 0x3F
nst_l           = 0x40
nst_m           = 0x41
nst_h           = 0x42
idx_l           = 0x43
idx_m           = 0x44
idx_h           = 0x45
lvl_l           = 0x46
lvl_h           = 0x47
nbytes_l        = 0x48
nbytes_h        = 0x49
p1_l            = 0x4A
p1_h            = 0x4B
p2_l            = 0x4C
p2_h            = 0x4D
prod1_0         = 0x4E
prod1_1         = 0x4F
prod1_2         = 0x50
prod1_3         = 0x51
prod2_0         = 0x52
prod2_1         = 0x53
prod2_2         = 0x54
prod2_3         = 0x55
tmp0            = 0x56
tmp1            = 0x57
tmp2            = 0x58
tmp3            = 0x59
tmp4            = 0x5A
tmp5            = 0x5B
div_l           = 0x5C
div_m           = 0x5D
div_h           = 0x5E
rem             = 0x5F
region_n        = 0x60
first_region    = 0x61
sizes           = 0x62          ; 4 bytes
pos             = 0x66          ; 4 bytes
npos            = 0x6A          ; 4 bytes
p2_any          = 0x6E
; stack starts at 0x70

        .org    0x0030
start:
        mov     sp, #0x6F
        setb    ti
        mov     map_l, #<maps
        mov     map_h, #>maps
        mov     prod1_0, #1
        mov     prod1_1, #0
        mov     prod1_2, #0
        mov     prod1_3, #0
        mov     prod2_0, #1
        mov     prod2_1, #0
        mov     prod2_2, #0
        mov     prod2_3, #0
        mov     region_n, #0
        mov     first_region, #1

region_loop:
        lcall   parse_region
        jnc     brskip1
        ljmp    all_done
brskip1:
        mov     a, height
        jnz     brskip2
        ljmp    region_loop
brskip2:
        inc     region_n
        lcall   solve_region
        ; prod1 *= p1
        mov     a, p1_l
        mov     tmp0, a
        mov     a, p1_h
        mov     tmp1, a
        mov     r0, #prod1_0
        lcall   mul32_16
        ; prod2 *= p2
        mov     a, p2_l
        mov     tmp0, a
        mov     a, p2_h
        mov     tmp1, a
        mov     r0, #prod2_0
        lcall   mul32_16
        ljmp    region_loop

all_done:
        mov     dptr, #msg_p1
        lcall   print_code
        mov     r0, #prod1_0
        lcall   print_u32
        mov     a, #0x0A
        lcall   putc
        mov     dptr, #msg_p2
        lcall   print_code
        mov     r0, #prod2_0
        lcall   print_u32
        mov     a, #0x0A
        lcall   putc
        mov     a, #0x0A
        lcall   putc
halt:
        ljmp    halt

; ============================================================
; Serial
; ============================================================
putc:
        mov     sbuf, a
putc_w:
        jnb     ti, putc_w
        clr     ti
        ret

print_code:
        clr     a
        movc    a, @a+dptr
        jnz     brskip3
        ljmp    print_code_done
brskip3:
        lcall   putc
        inc     dptr
        ljmp    print_code
print_code_done:
        ret

; print 32-bit little-endian value at IRAM r0
print_u32:
        mov     a, @r0
        mov     div_l, a
        inc     r0
        mov     a, @r0
        mov     div_m, a
        inc     r0
        mov     a, @r0
        mov     tmp2, a
        inc     r0
        mov     a, @r0
        mov     tmp3, a
        ; use 4-byte dividend in div_l/m, tmp2, tmp3
        mov     r1, #0                  ; digit count
print_u32_loop:
        lcall   div32_10
        mov     a, rem
        add     a, #'0'
        push    acc
        inc     r1
        mov     a, div_l
        orl     a, div_m
        orl     a, tmp2
        orl     a, tmp3
        jz     brskip4
        ljmp    print_u32_loop
brskip4:
print_u32_out:
        pop     acc
        lcall   putc
        djnz    r1, print_u32_out
        ret

; dividend div_l, div_m, tmp2, tmp3  /= 10, remainder in rem
div32_10:
        mov     rem, #0
        mov     r2, #32
div32_10_bit:
        clr     c
        mov     a, div_l
        rlc     a
        mov     div_l, a
        mov     a, div_m
        rlc     a
        mov     div_m, a
        mov     a, tmp2
        rlc     a
        mov     tmp2, a
        mov     a, tmp3
        rlc     a
        mov     tmp3, a
        mov     a, rem
        rlc     a
        mov     rem, a
        clr     c
        subb    a, #10
        jnc     brskip5
        ljmp    div32_10_skip
brskip5:
        mov     rem, a
        orl     div_l, #1
div32_10_skip:
        djnz    r2, div32_10_bit
        ret

; ============================================================
; Parser. Carry set when input is exhausted.
; ============================================================
getc:
        mov     dpl, map_l
        mov     dph, map_h
        clr     a
        movc    a, @a+dptr
        jz      getc_eof
        push    acc
        mov     a, map_l
        add     a, #1
        mov     map_l, a
        mov     a, map_h
        addc    a, #0
        mov     map_h, a
        pop     acc
        ret
getc_eof:
        clr     a
        ret

parse_region:
        mov     width, #0
        mov     height, #0
        mov     nrobots, #0
        mov     gx, #0
        mov     gy, #0
        ; clear first 2048 of GRID to 0
        mov     dptr, #0x0000
        mov     tmp0, #0
        mov     tmp1, #8                ; 8*256
parse_clear:
        clr     a
        movx    @dptr, a
        inc     dptr
        djnz    tmp0, parse_clear
        djnz    tmp1, parse_clear

parse_char:
        lcall   getc
        jnz     brskip6
        ljmp    parse_eof
brskip6:
        cjne    a, #0x0D, brfar7
        sjmp    brskip7
brfar7:
        ljmp    parse_not_cr
brskip7:
        ljmp    parse_char
parse_not_cr:
        cjne    a, #0x0A, brfar8
        sjmp    brskip8
brfar8:
        ljmp    parse_cell
brskip8:
        ; newline
        mov     a, gx
        jz     brskip9
        ljmp    parse_eol
brskip9:
        ; blank line
        mov     a, height
        jnz     brskip10
        ljmp    parse_char
brskip10:
        clr     c
        ret
parse_eol:
        mov     a, width
        jz     brskip11
        ljmp    parse_check_w
brskip11:
        mov     width, gx
        ljmp    parse_row_done
parse_check_w:
        mov     a, gx
        cjne    a, width, brfar12
        sjmp    brskip12
brfar12:
        ljmp    parse_err_w
brskip12:
parse_row_done:
        inc     height
        mov     gy, height
        mov     gx, #0
        mov     a, height
        cjne    a, #33, brfar13
        sjmp    brskip13
brfar13:
        ljmp    parse_hok
brskip13:
parse_hok:
        jc     brskip14
        ljmp    parse_err_sz
brskip14:
        ljmp    parse_char

parse_cell:
        mov     tmp4, a                 ; save char
        mov     a, width
        jnz     brskip15
        ljmp    parse_store
brskip15:
        mov     a, gx
        cjne    a, width, brfar16
        sjmp    brskip16
brfar16:
        ljmp    parse_wok
brskip16:
parse_wok:
        jc     brskip17
        ljmp    parse_err_w
brskip17:
parse_store:
        mov     a, width
        jnz     brskip18
        ljmp    parse_first_row
brskip18:
        mov     a, gy
        mov     b, width
        mul     ab
        ljmp    parse_got_row
parse_first_row:
        clr     a
        mov     b, #0
parse_got_row:
        add     a, gx
        mov     gidx_l, a
        mov     a, b
        addc    a, #0
        mov     gidx_h, a
        ; bounds: index < 2048
        mov     a, gidx_h
        anl     a, #0xF8
        jz     brskip19
        ljmp    parse_err_sz
brskip19:
        mov     dpl, gidx_l
        mov     dph, gidx_h
        mov     a, tmp4
        cjne    a, #'#', brfar20
        sjmp    brskip20
brfar20:
        ljmp    parse_not_wall
brskip20:
        clr     a
        ljmp    parse_put
parse_not_wall:
        cjne    a, #'.', brfar21
        sjmp    brskip21
brfar21:
        ljmp    parse_not_path
brskip21:
        mov     a, #1
        ljmp    parse_put
parse_not_path:
        cjne    a, #'@', brfar22
        sjmp    brskip22
brfar22:
        ljmp    parse_not_bot
brskip22:
        mov     a, nrobots
        cjne    a, #4, brfar23
        sjmp    brskip23
brfar23:
        ljmp    parse_bot_ok
brskip23:
parse_bot_ok:
        jc     brskip24
        ljmp    parse_err_bot
brskip24:
        ; store robot x,y in XRAM 0xB000 + 2*i
        mov     a, nrobots
        rl      a
        mov     dptr, #0xB000
        add     a, dpl
        mov     dpl, a
        mov     a, gx
        movx    @dptr, a
        inc     dptr
        mov     a, gy
        movx    @dptr, a
        inc     nrobots
        mov     a, #2
        ljmp    parse_put_idx
parse_not_bot:
        cjne    a, #'S', brfar25
        sjmp    brskip25
brfar25:
        ljmp    parse_err_ch
brskip25:
        mov     a, #3
parse_put_idx:
        mov     dpl, gidx_l
        mov     dph, gidx_h
parse_put:
        movx    @dptr, a
        inc     gx
        ljmp    parse_char

parse_eof:
        mov     a, gx
        jnz     brskip26
        ljmp    parse_eof_h
brskip26:
        ; last line without newline
        mov     a, width
        jz     brskip27
        ljmp    parse_eof_w
brskip27:
        mov     width, gx
        ljmp    parse_eof_inc
parse_eof_w:
        mov     a, gx
        cjne    a, width, brfar28
        sjmp    brskip28
brfar28:
        ljmp    parse_err_w
brskip28:
parse_eof_inc:
        inc     height
parse_eof_h:
        mov     a, height
        jnz     brskip29
        ljmp    parse_eof_empty
brskip29:
        clr     c
        ret
parse_eof_empty:
        setb    c
        ret

parse_err_w:
        mov     dptr, #msg_err_w
        ljmp    die
parse_err_sz:
        mov     dptr, #msg_err_sz
        ljmp    die
parse_err_bot:
        mov     dptr, #msg_err_bot
        ljmp    die
parse_err_ch:
        mov     dptr, #msg_err_ch
        ljmp    die

die:
        lcall   print_code
        mov     a, #0x0A
        lcall   putc
        ljmp    halt

; ============================================================
; Region solver
; ============================================================
solve_region:
        mov     a, nrobots
        jnz     brskip30
        ljmp    solve_empty
brskip30:
        ; ncells = width * height, must be <= 2048
        mov     a, width
        mov     b, height
        mul     ab
        mov     a, b
        anl     a, #0xF8
        jz     brskip31
        ljmp    parse_err_sz
brskip31:
        lcall   clear_comp
        mov     p1_l, #0
        mov     p1_h, #0
        mov     robot_i, #0
solve_bots:
        mov     a, robot_i
        cjne    a, nrobots, brfar32
        sjmp    brskip32
brfar32:
        ljmp    solve_one
brskip32:
        ljmp    solve_p2
solve_one:
        lcall   load_robot_xy
        lcall   flood_robot
        lcall   build_moves
        lcall   part1_bfs
        ; p1 += dist
        mov     a, p1_l
        add     a, tmp0
        mov     p1_l, a
        mov     a, p1_h
        addc    a, #0
        mov     p1_h, a
        inc     robot_i
        ljmp    solve_bots
solve_p2:
        lcall   part2_bfs
        ret
solve_empty:
        mov     p1_l, #0
        mov     p1_h, #0
        mov     p2_l, #1
        mov     p2_h, #0
        ret

load_robot_xy:
        mov     a, robot_i
        rl      a
        mov     dptr, #0xB000
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     curx, a
        inc     dptr
        movx    a, @dptr
        mov     cury, a
        ret

clear_comp:
        mov     dptr, #0x1400
        mov     tmp0, #0
        mov     tmp1, #8
cc_loop:
        clr     a
        movx    @dptr, a
        inc     dptr
        djnz    tmp0, cc_loop
        djnz    tmp1, cc_loop
        ret

; grid index -> DPTR for GRID
dptr_grid:
        mov     dpl, gidx_l
        mov     dph, gidx_h
        ret

dptr_comp:
        mov     a, gidx_l
        mov     dpl, a
        mov     a, gidx_h
        add     a, #0x14
        mov     dph, a
        ret

; compute gidx from gx, gy
calc_gidx:
        mov     a, gy
        mov     b, width
        mul     ab
        add     a, gx
        mov     gidx_l, a
        mov     a, b
        addc    a, #0
        mov     gidx_h, a
        ret

; Flood fill from current robot. Sets sizes[robot_i], shelter local in tmp5.
flood_robot:
        mov     a, robot_i
        inc     a
        mov     comp_id, a
        mov     comp_size, #0
        mov     tmp5, #0xFF             ; shelter local, unset
        ; stack pointer in tmp2/tmp3 count
        mov     tmp2, #0                ; stack count
        mov     gx, curx
        mov     gy, cury
        lcall   ff_push
ff_loop:
        mov     a, tmp2
        jnz     brskip33
        ljmp    ff_done
brskip33:
        lcall   ff_pop
        lcall   calc_gidx
        lcall   dptr_comp
        movx    a, @dptr
        jz     brskip34
        ljmp    ff_loop
brskip34:
        lcall   dptr_grid
        movx    a, @dptr
        jnz     brskip35
        ljmp    ff_loop
brskip35:
        ; mark component
        lcall   dptr_comp
        mov     a, comp_id
        movx    @dptr, a
        ; record local cell
        mov     a, comp_size
        cjne    a, #64, brfar36
        sjmp    brskip36
brfar36:
        ljmp    ff_sz
brskip36:
ff_sz:
        jc     brskip37
        ljmp    ff_err_sz
brskip37:
        ; CELLX at 0x0800 + robot_i*64 + size
        mov     cell_i, comp_size
        lcall   local_ptr_x
        mov     a, gx
        movx    @dptr, a
        lcall   local_ptr_y
        mov     a, gy
        movx    @dptr, a
        ; shelter?
        lcall   calc_gidx
        lcall   dptr_grid
        movx    a, @dptr
        cjne    a, #3, brfar38
        sjmp    brskip38
brfar38:
        ljmp    ff_not_s
brskip38:
        mov     a, tmp5
        cjne    a, #0xFF, brfar39
        sjmp    brskip39
brfar39:
        ljmp    ff_err_s
brskip39:
        mov     tmp5, comp_size
ff_not_s:
        inc     comp_size
        ; push neighbors
        lcall   ff_try_left
        lcall   ff_try_right
        lcall   ff_try_up
        lcall   ff_try_down
        ljmp    ff_loop
ff_done:
        mov     a, tmp5
        cjne    a, #0xFF, brfar40
        sjmp    brskip40
brfar40:
        ljmp    ff_got_s
brskip40:
        ljmp    ff_err_s
ff_got_s:
        ; store size and shelter local: shelter at 0xB020 + robot_i
        mov     a, robot_i
        add     a, #sizes
        mov     r0, a
        mov     a, comp_size
        mov     @r0, a
        mov     a, robot_i
        mov     dptr, #0xB020
        add     a, dpl
        mov     dpl, a
        mov     a, tmp5
        movx    @dptr, a
        ; robot local: search local cells for start
        mov     cell_i, #0
ff_find_bot:
        mov     a, cell_i
        cjne    a, comp_size, brfar41
        sjmp    brskip41
brfar41:
        ljmp    ff_fb
brskip41:
        ljmp    ff_err_s
ff_fb:
        lcall   local_ptr_x
        movx    a, @dptr
        cjne    a, curx, brfar42
        sjmp    brskip42
brfar42:
        ljmp    ff_fb_next
brskip42:
        lcall   local_ptr_y
        movx    a, @dptr
        cjne    a, cury, brfar43
        sjmp    brskip43
brfar43:
        ljmp    ff_fb_next
brskip43:
        mov     a, robot_i
        mov     dptr, #0xB028
        add     a, dpl
        mov     dpl, a
        mov     a, cell_i
        movx    @dptr, a
        ret
ff_fb_next:
        inc     cell_i
        ljmp    ff_find_bot

ff_err_sz:
        mov     dptr, #msg_err_comp
        ljmp    die
ff_err_s:
        mov     dptr, #msg_err_shel
        ljmp    die

local_ptr_x:
        ; DPTR = 0x0800 + robot_i*64 + cell_i
        mov     a, robot_i
        mov     b, #64
        mul     ab
        add     a, cell_i
        mov     dpl, a
        mov     a, b
        addc    a, #0x08
        mov     dph, a
        ret

local_ptr_y:
        mov     a, robot_i
        mov     b, #64
        mul     ab
        add     a, cell_i
        mov     dpl, a
        mov     a, b
        addc    a, #0x0A
        mov     dph, a
        ret

ff_push:
        mov     a, tmp2
        cjne    a, #128, brfar44
        sjmp    brskip44
brfar44:
        ljmp    ff_push_ok
brskip44:
ff_push_ok:
        jc     brskip45
        ljmp    ff_err_sz
brskip45:
        mov     a, tmp2
        rl      a
        mov     dptr, #0x1C80
        add     a, dpl
        mov     dpl, a
        mov     a, #0
        addc    a, dph
        mov     dph, a
        mov     a, gx
        movx    @dptr, a
        inc     dptr
        mov     a, gy
        movx    @dptr, a
        inc     tmp2
        ret

ff_pop:
        dec     tmp2
        mov     a, tmp2
        rl      a
        mov     dptr, #0x1C80
        add     a, dpl
        mov     dpl, a
        mov     a, #0
        addc    a, dph
        mov     dph, a
        movx    a, @dptr
        mov     gx, a
        inc     dptr
        movx    a, @dptr
        mov     gy, a
        ret

ff_try_left:
        mov     a, gx
        jnz     brskip46
        ljmp    ff_try_ret
brskip46:
        dec     gx
        lcall   ff_maybe_push
        inc     gx
ff_try_ret:
        ret
ff_try_right:
        mov     a, gx
        inc     a
        cjne    a, width, brfar47
        sjmp    brskip47
brfar47:
        ljmp    ff_tr
brskip47:
ff_tr:
        jc     brskip48
        ljmp    ff_try_ret
brskip48:
        mov     gx, a
        lcall   ff_maybe_push
        dec     gx
        ret
ff_try_up:
        mov     a, gy
        jnz     brskip49
        ljmp    ff_try_ret
brskip49:
        dec     gy
        lcall   ff_maybe_push
        inc     gy
        ret
ff_try_down:
        mov     a, gy
        inc     a
        cjne    a, height, brfar50
        sjmp    brskip50
brfar50:
        ljmp    ff_td
brskip50:
ff_td:
        jc     brskip51
        ljmp    ff_try_ret
brskip51:
        mov     gy, a
        lcall   ff_maybe_push
        dec     gy
        ret

ff_maybe_push:
        lcall   calc_gidx
        lcall   dptr_grid
        movx    a, @dptr
        jnz     brskip52
        ljmp    ff_mp_no
brskip52:
        lcall   dptr_comp
        movx    a, @dptr
        jz     brskip53
        ljmp    ff_mp_no
brskip53:
        lcall   ff_push
ff_mp_no:
        ret

; MOVE layout: 0x0C00 + robot*256 + dir*64 + cell
move_ptr:
        ; robot_i, dir_i, cell_i -> DPTR
        mov     a, dir_i
        mov     b, #64
        mul     ab
        add     a, cell_i
        mov     tmp0, a
        mov     a, b
        addc    a, #0
        mov     tmp1, a
        mov     a, robot_i
        add     a, tmp1
        mov     dph, a
        mov     a, tmp0
        mov     dpl, a
        mov     a, dph
        add     a, #0x0C
        mov     dph, a
        ret

build_moves:
        mov     dir_i, #0
bm_dir:
        mov     cell_i, #0
bm_cell:
        mov     a, cell_i
        cjne    a, comp_size, brfar54
        sjmp    brskip54
brfar54:
        ljmp    bm_go
brskip54:
        ljmp    bm_next_dir
bm_go:
        lcall   local_ptr_x
        movx    a, @dptr
        mov     gx, a
        lcall   local_ptr_y
        movx    a, @dptr
        mov     gy, a
        ; apply dir
        mov     a, dir_i
        jnz     brskip55
        ljmp    bm_left
brskip55:
        cjne    a, #1, brfar56
        sjmp    brskip56
brfar56:
        ljmp    bm_n1
brskip56:
        ; right
        mov     a, gx
        inc     a
        cjne    a, width, brfar57
        sjmp    brskip57
brfar57:
        ljmp    bm_r1
brskip57:
bm_r1:  jnc     bm_stay
        mov     gx, a
        ljmp    bm_look
bm_n1:
        cjne    a, #2, brfar58
        sjmp    brskip58
brfar58:
        ljmp    bm_down
brskip58:
        ; up
        mov     a, gy
        jnz     brskip59
        ljmp    bm_stay
brskip59:
        dec     gy
        ljmp    bm_look
bm_down:
        mov     a, gy
        inc     a
        cjne    a, height, brfar60
        sjmp    brskip60
brfar60:
        ljmp    bm_d1
brskip60:
bm_d1:  jnc     bm_stay
        mov     gy, a
        ljmp    bm_look
bm_left:
        mov     a, gx
        jnz     brskip61
        ljmp    bm_stay
brskip61:
        dec     gx
bm_look:
        lcall   calc_gidx
        lcall   dptr_comp
        movx    a, @dptr
        cjne    a, comp_id, brfar62
        sjmp    brskip62
brfar62:
        ljmp    bm_stay
brskip62:
        ; find local index of gx,gy
        lcall   find_local
        ljmp    bm_store
bm_stay:
        mov     a, cell_i
bm_store:
        mov     tmp4, a
        lcall   move_ptr
        mov     a, tmp4
        movx    @dptr, a
        inc     cell_i
        ljmp    bm_cell
bm_next_dir:
        inc     dir_i
        mov     a, dir_i
        cjne    a, #4, brfar63
        sjmp    brskip63
brfar63:
        ljmp    bm_dir
brskip63:
        ret

find_local:
        mov     tmp3, cell_i            ; save
        mov     cell_i, #0
fl_loop:
        mov     a, cell_i
        cjne    a, comp_size, brfar64
        sjmp    brskip64
brfar64:
        ljmp    fl_go
brskip64:
        mov     cell_i, tmp3
        mov     dptr, #msg_err_shel
        ljmp    die
fl_go:
        lcall   local_ptr_x
        movx    a, @dptr
        cjne    a, gx, brfar65
        sjmp    brskip65
brfar65:
        ljmp    fl_next
brskip65:
        lcall   local_ptr_y
        movx    a, @dptr
        cjne    a, gy, brfar66
        sjmp    brskip66
brfar66:
        ljmp    fl_next
brskip66:
        mov     a, cell_i
        mov     cell_i, tmp3
        ret
fl_next:
        inc     cell_i
        ljmp    fl_loop

; ============================================================
; Part 1: BFS on this robot's local graph. Distance in tmp0.
; ============================================================
part1_bfs:
        ; robot local -> tmp1, shelter -> tmp5 already stored in XRAM
        mov     a, robot_i
        mov     dptr, #0xB028
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     tmp1, a                 ; start local
        mov     a, robot_i
        mov     dptr, #0xB020
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     tmp5, a                 ; shelter local
        ; clear dist
        mov     dptr, #0x1C00
        mov     r2, #64
        mov     a, #0xFF
p1_clr:
        movx    @dptr, a
        inc     dptr
        djnz    r2, p1_clr
        ; dist[start]=0, queue
        mov     dptr, #0x1C00
        mov     a, tmp1
        add     a, dpl
        mov     dpl, a
        clr     a
        movx    @dptr, a
        mov     dptr, #0x1C40
        mov     a, tmp1
        movx    @dptr, a
        mov     r3, #0                  ; q head
        mov     r4, #1                  ; q tail
p1_loop:
        mov     a, r3
        xrl     a, r4
        jnz     p1_pop
        mov     dptr, #msg_err_bfs
        ljmp    die
p1_pop:
        mov     dptr, #0x1C40
        mov     a, r3
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     cell_i, a
        inc     r3
        cjne    a, tmp5, brfar68
        sjmp    brskip68
brfar68:
        ljmp    p1_exp
brskip68:
        ; found
        mov     dptr, #0x1C00
        mov     a, cell_i
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     tmp0, a
        ret
p1_exp:
        mov     dir_i, #0
p1_dir:
        lcall   move_ptr
        movx    a, @dptr
        mov     tmp4, a                 ; neighbor
        cjne    a, cell_i, brfar69
        sjmp    brskip69
brfar69:
        ljmp    p1_nb
brskip69:
        ljmp    p1_nd
p1_nb:
        mov     dptr, #0x1C00
        mov     a, tmp4
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        cjne    a, #0xFF, brfar70
        sjmp    brskip70
brfar70:
        ljmp    p1_nd
brskip70:
        ; dist[cell]+1
        mov     dptr, #0x1C00
        mov     a, cell_i
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        inc     a
        mov     tmp0, a
        mov     dptr, #0x1C00
        mov     a, tmp4
        add     a, dpl
        mov     dpl, a
        mov     a, tmp0
        movx    @dptr, a
        mov     dptr, #0x1C40
        mov     a, r4
        add     a, dpl
        mov     dpl, a
        mov     a, tmp4
        movx    @dptr, a
        inc     r4
p1_nd:
        inc     dir_i
        mov     a, dir_i
        cjne    a, #4, brfar71
        sjmp    brskip71
brfar71:
        ljmp    p1_dir
brskip71:
        ljmp    p1_loop

; ============================================================
; Part 2: dense BFS over joint local positions
; ============================================================
part2_bfs:
        lcall   calc_nstates
        lcall   check_nstates
        ; nbytes = (nstates+7)>>3
        mov     a, nst_l
        add     a, #7
        mov     nbytes_l, a
        mov     a, nst_m
        addc    a, #0
        mov     nbytes_h, a
        lcall   nstates_to_nbytes
        lcall   clear_bitsets
        ; start index
        lcall   load_start_pos
        lcall   encode_pos
        lcall   bit_set_vis
        lcall   bit_set_cur
        lcall   is_goal_pos
        jc     brskip73
        ljmp    p2_start_go
brskip73:
        mov     p2_l, #0
        mov     p2_h, #0
        ret
p2_start_go:
        mov     lvl_l, #0
        mov     lvl_h, #0
p2_level:
        ; if level grows too far, fail
        mov     a, lvl_h
        cjne    a, #0x04, brfar74
        sjmp    brskip74
brfar74:
        ljmp    p2_lvl_ok
brskip74:
p2_lvl_ok:
        jc     brskip75
        ljmp    p2_err_bfs
brskip75:
        lcall   clear_next
        mov     p2_any, #0              ; any next?
        ; scan current bits
        mov     idx_l, #0
        mov     idx_m, #0
        mov     idx_h, #0
p2_scan:
        lcall   idx_ge_nstates
        jnc     brskip76
        ljmp    p2_scan_done
brskip76:
        lcall   bit_test_cur
        jc     brskip77
        ljmp    p2_scan_next
brskip77:
        lcall   save_scan_idx
        lcall   decode_idx
        mov     dir_i, #0
p2_dir:
        lcall   apply_dir
        lcall   is_goal_npos
        jc     brskip78
        ljmp    p2_not_goal
brskip78:
        ; answer = level+1
        mov     a, lvl_l
        add     a, #1
        mov     p2_l, a
        mov     a, lvl_h
        addc    a, #0
        mov     p2_h, a
        ret
p2_not_goal:
        lcall   encode_npos
        lcall   bit_test_vis
        jnc     brskip79
        ljmp    p2_seen
brskip79:
        lcall   bit_set_vis
        lcall   bit_set_next
        mov     p2_any, #1
p2_seen:
        inc     dir_i
        mov     a, dir_i
        cjne    a, #4, brfar80
        sjmp    brskip80
brfar80:
        ljmp    p2_dir
brskip80:
        lcall   rest_scan_idx
p2_scan_next:
        lcall   idx_inc
        ljmp    p2_scan
p2_scan_done:
        mov     a, p2_any
        jnz     brskip81
        ljmp    p2_err_bfs
brskip81:
        lcall   copy_next_to_cur
        mov     a, lvl_l
        add     a, #1
        mov     lvl_l, a
        mov     a, lvl_h
        addc    a, #0
        mov     lvl_h, a
        ljmp    p2_level

p2_err_st:
        mov     dptr, #msg_err_st
        ljmp    die
p2_err_bfs:
        mov     dptr, #msg_err_bfs
        ljmp    die

calc_nstates:
        mov     nst_l, #1
        mov     nst_m, #0
        mov     nst_h, #0
        mov     robot_i, #0
cns_loop:
        mov     a, robot_i
        cjne    a, nrobots, brfar82
        sjmp    brskip82
brfar82:
        ljmp    cns_go
brskip82:
        ret
cns_go:
        mov     a, robot_i
        add     a, #sizes
        mov     r0, a
        mov     a, @r0
        mov     b, a
        ; nst *= size  (24x8)
        lcall   mul24_8_nst
        inc     robot_i
        ljmp    cns_loop

; nst = nst * B, B=size
mul24_8_nst:
        mov     tmp1, b
        mov     a, nst_l
        mov     b, tmp1
        mul     ab
        mov     nst_l, a
        mov     tmp0, b
        mov     a, nst_m
        mov     b, tmp1
        mul     ab
        add     a, tmp0
        mov     nst_m, a
        mov     a, b
        addc    a, #0
        mov     tmp0, a
        mov     a, nst_h
        mov     b, tmp1
        mul     ab
        add     a, tmp0
        mov     nst_h, a
        ret

check_nstates:
        ; fail if nstates==0 or nstates>98304 (0x018000)
        mov     a, nst_l
        orl     a, nst_m
        orl     a, nst_h
        jnz     brskip83
        ljmp    p2_err_st
brskip83:
        mov     a, nst_h
        jnz     brskip84
        ljmp    cns_ok16
brskip84:
        cjne    a, #1, brfar85
        sjmp    brskip85
brfar85:
        ljmp    p2_err_st
brskip85:
        ; nst_h==1: must have nst_m < 0x80, and if nst_m==0x80 then nst_l==0 and equal 98304 is OK
        mov     a, nst_m
        clr     c
        subb    a, #0x80
        jnc     brskip86
        ljmp    cns_ok16
brskip86:
        jz     brskip87
        ljmp    p2_err_st
brskip87:
        mov     a, nst_l
        jz     brskip88
        ljmp    p2_err_st
brskip88:
cns_ok16:
        ret

nstates_to_nbytes:
        ; nbytes = (nstates + 7) >> 3
        mov     a, nst_l
        add     a, #7
        mov     idx_l, a
        mov     a, nst_m
        addc    a, #0
        mov     idx_m, a
        mov     a, nst_h
        addc    a, #0
        mov     idx_h, a
        ; >>3
        mov     r2, #3
ntn_sh:
        clr     c
        mov     a, idx_h
        rrc     a
        mov     idx_h, a
        mov     a, idx_m
        rrc     a
        mov     idx_m, a
        mov     a, idx_l
        rrc     a
        mov     idx_l, a
        djnz    r2, ntn_sh
        mov     nbytes_l, idx_l
        mov     nbytes_h, idx_m
        ret

clear_bitsets:
        mov     dptr, #0x2000
        lcall   clear_nbytes_at
        mov     dptr, #0x5000
        lcall   clear_nbytes_at
        mov     dptr, #0x8000
        lcall   clear_nbytes_at
        ret

clear_next:
        mov     dptr, #0x8000
        lcall   clear_nbytes_at
        ret

clear_nbytes_at:
        mov     tmp0, nbytes_l
        mov     tmp1, nbytes_h
        mov     a, tmp0
        orl     a, tmp1
        jnz     brskip89
        ljmp    cnb_done
brskip89:
cnb_loop:
        clr     a
        movx    @dptr, a
        inc     dptr
        mov     a, tmp0
        jz     brskip90
        ljmp    cnb_dec
brskip90:
        dec     tmp1
cnb_dec:
        dec     tmp0
        mov     a, tmp0
        orl     a, tmp1
        jz     brskip91
        ljmp    cnb_loop
brskip91:
cnb_done:
        ret

copy_next_to_cur:
        mov     tmp0, nbytes_l
        mov     tmp1, nbytes_h
        mov     r2, #0
        mov     r3, #0
cnc_loop:
        mov     a, r2
        cjne    a, tmp0, brfar92
        sjmp    brskip92
brfar92:
        ljmp    cnc_go
brskip92:
        mov     a, r3
        cjne    a, tmp1, brfar93
        sjmp    brskip93
brfar93:
        ljmp    cnc_go
brskip93:
        ret
cnc_go:
        mov     dpl, r2
        mov     dph, r3
        mov     a, dph
        add     a, #0x80
        mov     dph, a
        movx    a, @dptr
        mov     tmp5, a
        mov     dpl, r2
        mov     dph, r3
        mov     a, dph
        add     a, #0x50
        mov     dph, a
        mov     a, tmp5
        movx    @dptr, a
        inc     r2
        cjne    r2, #0, brfar94
        sjmp    brskip94
brfar94:
        ljmp    cnc_loop
brskip94:
        inc     r3
        ljmp    cnc_loop

save_scan_idx:
        mov     dptr, #0xB030
        mov     a, idx_l
        movx    @dptr, a
        inc     dptr
        mov     a, idx_m
        movx    @dptr, a
        inc     dptr
        mov     a, idx_h
        movx    @dptr, a
        ret

rest_scan_idx:
        mov     dptr, #0xB030
        movx    a, @dptr
        mov     idx_l, a
        inc     dptr
        movx    a, @dptr
        mov     idx_m, a
        inc     dptr
        movx    a, @dptr
        mov     idx_h, a
        ret

idx_inc:
        inc     idx_l
        mov     a, idx_l
        jz     brskip95
        ljmp    idx_inc_done
brskip95:
        inc     idx_m
        mov     a, idx_m
        jz     brskip96
        ljmp    idx_inc_done
brskip96:
        inc     idx_h
idx_inc_done:
        ret

; carry set if idx >= nstates
idx_ge_nstates:
        clr     c
        mov     a, idx_h
        subb    a, nst_h
        jnc     brskip97
        ljmp    idx_lt
brskip97:
        jz     brskip98
        ljmp    idx_ge
brskip98:
        mov     a, idx_m
        subb    a, nst_m
        jnc     brskip99
        ljmp    idx_lt
brskip99:
        jz     brskip100
        ljmp    idx_ge
brskip100:
        mov     a, idx_l
        subb    a, nst_l
        jnc     brskip101
        ljmp    idx_lt
brskip101:
idx_ge:
        setb    c
        ret
idx_lt:
        clr     c
        ret

; bit operations use idx_* 
bit_addr:
        ; DPTR = base in tmp2/tmp3 + idx/8, tmp4 = mask
        mov     a, idx_l
        mov     div_l, a
        mov     a, idx_m
        mov     div_m, a
        mov     a, idx_h
        mov     div_h, a
        mov     r2, #3
ba_sh:
        clr     c
        mov     a, div_h
        rrc     a
        mov     div_h, a
        mov     a, div_m
        rrc     a
        mov     div_m, a
        mov     a, div_l
        rrc     a
        mov     div_l, a
        djnz    r2, ba_sh
        mov     a, div_l
        add     a, tmp2
        mov     dpl, a
        mov     a, div_m
        addc    a, tmp3
        mov     dph, a
        mov     a, idx_l
        anl     a, #7
        mov     rem, a
        mov     dptr, #bitmask
        mov     a, rem
        movc    a, @a+dptr
        mov     tmp4, a
        ; restore data dptr already overwritten. Recompute data pointer.
        mov     a, div_l
        add     a, tmp2
        mov     dpl, a
        mov     a, div_m
        addc    a, tmp3
        mov     dph, a
        ret

bit_test_at:
        lcall   bit_addr
        movx    a, @dptr
        anl     a, tmp4
        jnz     brskip102
        ljmp    bt_no
brskip102:
        setb    c
        ret
bt_no:
        clr     c
        ret

bit_set_at:
        lcall   bit_addr
        movx    a, @dptr
        orl     a, tmp4
        movx    @dptr, a
        ret

bit_test_vis:
        mov     tmp2, #0x00
        mov     tmp3, #0x20
        ljmp    bit_test_at
bit_set_vis:
        mov     tmp2, #0x00
        mov     tmp3, #0x20
        ljmp    bit_set_at
bit_test_cur:
        mov     tmp2, #0x00
        mov     tmp3, #0x50
        ljmp    bit_test_at
bit_set_cur:
        mov     tmp2, #0x00
        mov     tmp3, #0x50
        ljmp    bit_set_at
bit_set_next:
        mov     tmp2, #0x00
        mov     tmp3, #0x80
        ljmp    bit_set_at

load_start_pos:
        mov     robot_i, #0
lsp:
        mov     a, robot_i
        cjne    a, nrobots, brfar103
        sjmp    brskip103
brfar103:
        ljmp    lsp_go
brskip103:
        ret
lsp_go:
        mov     a, robot_i
        mov     dptr, #0xB028
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     r0, robot_i
        mov     a, r0
        add     a, #pos
        mov     r0, a
        movx    a, @dptr                ; reload
        ; dptr still at robot local after movx? movx doesn't change dptr
        mov     @r0, a
        inc     robot_i
        ljmp    lsp

; encode pos[] into idx
encode_pos:
        mov     idx_l, #0
        mov     idx_m, #0
        mov     idx_h, #0
        mov     robot_i, #0
ep_loop:
        mov     a, robot_i
        cjne    a, nrobots, brfar104
        sjmp    brskip104
brfar104:
        ljmp    ep_go
brskip104:
        ret
ep_go:
        mov     a, robot_i
        add     a, #sizes
        mov     r0, a
        mov     b, @r0
        lcall   mul24_idx_b
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, @r0
        add     a, idx_l
        mov     idx_l, a
        mov     a, idx_m
        addc    a, #0
        mov     idx_m, a
        mov     a, idx_h
        addc    a, #0
        mov     idx_h, a
        inc     robot_i
        ljmp    ep_loop

encode_npos:
        ; Encode npos without clobbering the decoded parent in pos.
        mov     dptr, #0xB034
        mov     robot_i, #0
en_save:
        mov     a, robot_i
        cjne    a, nrobots, en_save_go
        ljmp    en_copy
en_save_go:
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, @r0
        movx    @dptr, a
        inc     dptr
        inc     robot_i
        ljmp    en_save
en_copy:
        mov     robot_i, #0
en_cloop:
        mov     a, robot_i
        cjne    a, nrobots, en_copy_go
        lcall   encode_pos
        mov     dptr, #0xB034
        mov     robot_i, #0
en_rest:
        mov     a, robot_i
        cjne    a, nrobots, en_rest_go
        ret
en_rest_go:
        movx    a, @dptr
        mov     tmp0, a
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, tmp0
        mov     @r0, a
        inc     dptr
        inc     robot_i
        ljmp    en_rest
en_copy_go:
        mov     a, robot_i
        add     a, #npos
        mov     r0, a
        mov     a, @r0
        mov     tmp0, a
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, tmp0
        mov     @r0, a
        inc     robot_i
        ljmp    en_cloop

; idx *= B
mul24_idx_b:
        mov     tmp1, b
        mov     a, idx_l
        mov     b, tmp1
        mul     ab
        mov     idx_l, a
        mov     tmp0, b
        mov     a, idx_m
        mov     b, tmp1
        mul     ab
        add     a, tmp0
        mov     idx_m, a
        mov     a, b
        addc    a, #0
        mov     tmp0, a
        mov     a, idx_h
        mov     b, tmp1
        mul     ab
        add     a, tmp0
        mov     idx_h, a
        ret

decode_idx:
        mov     a, idx_l
        mov     div_l, a
        mov     a, idx_m
        mov     div_m, a
        mov     a, idx_h
        mov     div_h, a
        mov     a, nrobots
        mov     robot_i, a
di_loop:
        mov     a, robot_i
        jnz     brskip106
        ljmp    di_done
brskip106:
        dec     robot_i
        mov     a, robot_i
        add     a, #sizes
        mov     r0, a
        mov     b, @r0
        lcall   div24_b
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, rem
        mov     @r0, a
        ljmp    di_loop
di_done:
        ret

; div_l/m/h /= B, rem in rem. B already set by caller? set here from caller
div24_b:
        ; save divisor
        mov     tmp1, b
        mov     rem, #0
        mov     r2, #24
d24_bit:
        clr     c
        mov     a, div_l
        rlc     a
        mov     div_l, a
        mov     a, div_m
        rlc     a
        mov     div_m, a
        mov     a, div_h
        rlc     a
        mov     div_h, a
        mov     a, rem
        rlc     a
        mov     rem, a
        clr     c
        subb    a, tmp1
        jnc     brskip107
        ljmp    d24_skip
brskip107:
        mov     rem, a
        orl     div_l, #1
d24_skip:
        djnz    r2, d24_bit
        ret

apply_dir:
        mov     robot_i, #0
ad_loop:
        mov     a, robot_i
        cjne    a, nrobots, brfar108
        sjmp    brskip108
brfar108:
        ljmp    ad_go
brskip108:
        ret
ad_go:
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, @r0
        mov     cell_i, a
        lcall   move_ptr
        movx    a, @dptr
        mov     tmp0, a
        mov     a, robot_i
        add     a, #npos
        mov     r0, a
        mov     a, tmp0
        mov     @r0, a
        inc     robot_i
        ljmp    ad_loop

is_goal_pos:
        mov     robot_i, #0
igp:
        mov     a, robot_i
        cjne    a, nrobots, brfar109
        sjmp    brskip109
brfar109:
        ljmp    igp_go
brskip109:
        setb    c
        ret
igp_go:
        mov     a, robot_i
        mov     dptr, #0xB020
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     tmp0, a
        mov     a, robot_i
        add     a, #pos
        mov     r0, a
        mov     a, @r0
        cjne    a, tmp0, brfar110
        sjmp    brskip110
brfar110:
        ljmp    igp_no
brskip110:
        inc     robot_i
        ljmp    igp
igp_no:
        clr     c
        ret

is_goal_npos:
        mov     robot_i, #0
ign:
        mov     a, robot_i
        cjne    a, nrobots, brfar111
        sjmp    brskip111
brfar111:
        ljmp    ign_go
brskip111:
        setb    c
        ret
ign_go:
        mov     a, robot_i
        mov     dptr, #0xB020
        add     a, dpl
        mov     dpl, a
        movx    a, @dptr
        mov     tmp0, a
        mov     a, robot_i
        add     a, #npos
        mov     r0, a
        mov     a, @r0
        cjne    a, tmp0, brfar112
        sjmp    brskip112
brfar112:
        ljmp    ign_no
brskip112:
        inc     robot_i
        ljmp    ign
ign_no:
        clr     c
        ret

; product at r0 (4 bytes LE) *= tmp0/tmp1 (16-bit)
mul32_16:
        ; schoolbook: result in tmp2.. via scratch at 0xB040 not needed
        ; Use repeated addition if multiplier small? Region totals < 1000.
        ; 16-bit multiplier, do shift-add 16 times.
        mov     a, @r0
        mov     tmp2, a
        inc     r0
        mov     a, @r0
        mov     tmp3, a
        inc     r0
        mov     a, @r0
        mov     tmp4, a
        inc     r0
        mov     a, @r0
        mov     tmp5, a
        ; zero dest
        dec     r0
        dec     r0
        dec     r0
        clr     a
        mov     @r0, a
        inc     r0
        mov     @r0, a
        inc     r0
        mov     @r0, a
        inc     r0
        mov     @r0, a
        dec     r0
        dec     r0
        dec     r0
        mov     r2, #16
m32_bit:
        mov     a, tmp0
        anl     a, #1
        jnz     brskip113
        ljmp    m32_noadd
brskip113:
        ; dest += multiplicand (tmp2..tmp5)
        clr     c
        mov     a, @r0
        addc    a, tmp2
        mov     @r0, a
        inc     r0
        mov     a, @r0
        addc    a, tmp3
        mov     @r0, a
        inc     r0
        mov     a, @r0
        addc    a, tmp4
        mov     @r0, a
        inc     r0
        mov     a, @r0
        addc    a, tmp5
        mov     @r0, a
        dec     r0
        dec     r0
        dec     r0
m32_noadd:
        ; multiplicand <<= 1
        clr     c
        mov     a, tmp2
        rlc     a
        mov     tmp2, a
        mov     a, tmp3
        rlc     a
        mov     tmp3, a
        mov     a, tmp4
        rlc     a
        mov     tmp4, a
        mov     a, tmp5
        rlc     a
        mov     tmp5, a
        ; multiplier >>= 1
        clr     c
        mov     a, tmp1
        rrc     a
        mov     tmp1, a
        mov     a, tmp0
        rrc     a
        mov     tmp0, a
        djnz    r2, m32_bit
        ret

bitmask:
        .db     0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80

msg_p1:
        .ascii  "P1="
        .db     0
msg_p2:
        .ascii  "P2="
        .db     0
msg_err_w:
        .ascii  "ERR width"
        .db     0
msg_err_sz:
        .ascii  "ERR size"
        .db     0
msg_err_bot:
        .ascii  "ERR robots"
        .db     0
msg_err_ch:
        .ascii  "ERR char"
        .db     0
msg_err_comp:
        .ascii  "ERR comp"
        .db     0
msg_err_shel:
        .ascii  "ERR shelter"
        .db     0
msg_err_bfs:
        .ascii  "ERR bfs"
        .db     0
msg_err_st:
        .ascii  "ERR states"
        .db     0

maps:
        .include "maps.inc"
