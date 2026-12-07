"""Alembic environment of the operational database (URL from TWIN_DATABASE_URL or the -x url=... option)."""
import os
from alembic import context
from sqlalchemy import engine_from_config, pool
from digital_twin_gateway.ops.schema import Base

config = context.config
url = context.get_x_argument(as_dictionary=True).get('url') or config.get_main_option('sqlalchemy.url') or os.environ.get('TWIN_DATABASE_URL')
if not url:
    raise SystemExit('TWIN_DATABASE_URL is not set')
target_metadata = Base.metadata


def run_offline():
    context.configure(url=url, target_metadata=target_metadata, literal_binds=True, compare_type=True)
    with context.begin_transaction():
        context.run_migrations()


def run_online():
    engine = engine_from_config({'sqlalchemy.url': url}, prefix='sqlalchemy.', poolclass=pool.NullPool)
    with engine.connect() as connection:
        context.configure(connection=connection, target_metadata=target_metadata, compare_type=True,
                          render_as_batch=connection.dialect.name == 'sqlite')
        with context.begin_transaction():
            context.run_migrations()


if context.is_offline_mode():
    run_offline()
else:
    run_online()
