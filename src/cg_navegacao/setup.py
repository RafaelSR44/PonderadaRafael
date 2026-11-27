from setuptools import setup

package_name = 'cg_navegacao'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rafael Santana Rodrigues',
    maintainer_email='todo@todo.todo',
    description='Navegação autônoma no Culling Games (A* e mapeamento por fronteiras)',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'parte1 = cg_navegacao.parte1_navegacao:main',
            'parte2 = cg_navegacao.parte2_mapeamento:main',
            'avaliacao = cg_navegacao.avaliacao_offline:main',
        ],
    },
)
