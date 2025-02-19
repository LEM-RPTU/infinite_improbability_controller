import casadi
from typing import List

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

def split_casadi_mx(casadi_mx: casadi.MX, number_of_entries: int):
    result = casadi_mx[0:number_of_entries]
    rest = casadi_mx[number_of_entries:]
    return (result, rest)

def reshape_to_column_major_matrix(casadi_mx: casadi.MX, rows, columns) -> casadi.MX:
    if casadi_mx.size()[0] != rows * columns:
        raise ValueError(f"Expected {rows * columns} elements, but got {casadi_mx.size()[0]}")
    else:
        return casadi.reshape(casadi_mx, rows, columns)
    
def split_and_reshape_solution_according_to_template(solution: casadi.MX, template_list: List[casadi.SX]):
    return_list = []
    remaining_solution = solution
    for template in template_list:
        num_rows = template.size1()
        num_cols = template.size2()
        num_entries = num_rows * num_cols
        desired_part_of_solution, remaining_solution = split_casadi_mx(remaining_solution, num_entries)
        desired_part_reshaped = reshape_to_column_major_matrix(desired_part_of_solution, num_rows, num_cols)
        return_list.append(desired_part_reshaped)
    if(not remaining_solution.is_empty()):
        raise ValueError("After seperating 'sym_opt' into its components (like optimal states and inputs), there has to be nothing left in 'sym_opt'")
    return tuple(return_list)