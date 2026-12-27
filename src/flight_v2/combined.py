"""Run the flight controller and compass together in one game overlay."""

from .__main__ import main


if __name__ == '__main__':
    raise SystemExit(main(combined=True))
