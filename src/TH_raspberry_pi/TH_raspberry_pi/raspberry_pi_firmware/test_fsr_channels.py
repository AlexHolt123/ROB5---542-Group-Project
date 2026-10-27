while True:
    values = []

    for channel in range(8):
        values.append(
            read_mcp3208(channel, CS_FSR)
        )

    print(
        "CH0:", values[0],
        "CH1:", values[1],
        "CH2:", values[2],
        "CH3:", values[3],
        "CH4:", values[4],
        "CH5:", values[5],
        "CH6:", values[6],
        "CH7:", values[7]
    )

    time.sleep_ms(200)