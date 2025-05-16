import argparse

def get_param(name):
  arg_parser = argparse.ArgumentParser()
  arg_parser.add_argument(f"--{name}", type=float, default=1.0)
  args, _ = arg_parser.parse_known_args()
  return getattr(args, name)