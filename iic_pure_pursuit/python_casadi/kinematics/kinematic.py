from dataclasses import dataclass

@dataclass
class KinematicInformation:
    name: str
    sample_time: float
    state_dimension: int
    input_dimension: int
    parameter_dimension: int
    state_index: dict
    input_index: dict
    parameter_index: dict

    def print(self):
        print(f"Kinematic Model Information:")
        print(f"Name: {self.name}")
        print(f"Sample Time: {self.sample_time}")
        print(f"State Dimension: {self.state_dimension}")
        print(f"Input Dimension: {self.input_dimension}")
        print(f"States:")
        for key, value in self.state_index.items():
            print(f"State Index[{value}]: {key}")
        print(f"Inputs:")
        for key, value in self.input_index.items():
            print(f"Input Index[{value}]: {key}")
        print(f"Parameters:")
        for key, value in self.parameter_index.items():
            print(f"Parameter Index[{value}]: {key}")