"""More OFFLINE optimization of the same regularized network, no MCU growth."""

from threadpoolctl import threadpool_limits
from balance_directions import main

if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main(method="long_fit_balanced_mlp", iterations=2500, result_name="long_fit.json")
