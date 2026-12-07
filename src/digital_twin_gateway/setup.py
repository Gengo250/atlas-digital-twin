from glob import glob
from setuptools import find_packages, setup

setup(
    name='digital_twin_gateway', version='0.1.0',
    packages=find_packages(exclude=['test']),
    # Alembic migrations (operational database) are data for alembic, not an importable package.
    package_data={'digital_twin_gateway.ops': ['migrations/env.py', 'migrations/script.py.mako', 'migrations/versions/*.py']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/digital_twin_gateway']),
        ('share/digital_twin_gateway', ['package.xml', 'README.md', 'requirements.txt']),
        ('share/digital_twin_gateway/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'anyio>=4,<5', 'fastapi>=0.115,<1', 'pydantic>=2.10,<3',
                      'uvicorn>=0.30,<1', 'websockets>=14,<16',
                      # operations (Phases 10-12): operational DB, auth, object store, metrics
                      'SQLAlchemy>=2.0,<3', 'alembic>=1.13,<2', 'psycopg[binary]>=3.2,<4', 'argon2-cffi>=23',
                      'minio>=7.2,<8', 'prometheus_client>=0.20,<1'],
    tests_require=['pytest', 'pytest-asyncio', 'httpx', 'jsonschema'],
    zip_safe=True, maintainer='gengo', maintainer_email='gengo@example.com',
    description='ATLAS Gateway: ROS telemetry, validated world commands, operations API', license='Apache-2.0',
    entry_points={'console_scripts': ['gateway = digital_twin_gateway.main:main',
        'simulation_pose_adapter = digital_twin_gateway.ros.simulation_adapter:main']},
)
