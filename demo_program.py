def build_demo_program():
    return bytes([
        0xA2, 0x00,             # 8000: LDX #$00
        0xA9, 0x01,             # 8002: LDA #$01
        0x8D, 0x00, 0x02,       # 8004: STA $0200
        0xE8,                   # 8007: INX
        0x8A,                   # 8008: TXA
        0x29, 0x07,             # 8009: AND #$07
        0x18,                   # 800B: CLC
        0x69, 0x01,             # 800C: ADC #$01
        0x8D, 0x01, 0x02,       # 800E: STA $0201
        0x4C, 0x07, 0x80,       # 8011: JMP $8007
    ])