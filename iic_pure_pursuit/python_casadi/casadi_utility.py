import casadi

def reshape_to_n_columns(casadi_sx: casadi.SX, number_columns: int):
    size = casadi_sx.size()
    num_elements = size[0] * size[1]
    number_row = num_elements // number_columns
    return casadi.reshape(casadi_sx, number_row, number_columns)

def reshape_to_n_rows(casadi_sx: casadi.SX, number_rows: int):
    size = casadi_sx.size()
    number_of_elements = size[0] * size[1]
    number_col = number_of_elements // number_rows
    return casadi.reshape(casadi_sx, number_rows, number_col)