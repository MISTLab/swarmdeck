"""Markers and options for explicitly selected deployment integration tests."""


def pytest_addoption(parser):
    parser.addoption(
        "--run-v2-images",
        action="store_true",
        default=False,
        help="run the exploration v2 image smoke (test_v2_images.py) in built images",
    )


def pytest_configure(config):
    config.addinivalue_line(
        "markers", "docker: requires Docker and a prebuilt ROS image"
    )
