from simulation import Simulator, SimulationConfig


def test_simulator_runs():
    config = SimulationConfig(
        num_cores=2,
        steps=10,
        enable_sdr=False
    )

    sim = Simulator(config)

    import asyncio
    asyncio.run(sim.run())

    assert sim.metrics["ops"] > 0