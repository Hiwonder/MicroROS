from setuptools import setup, find_packages

setup(
    name="speech",
    version="2.1.0",
    packages=find_packages(),
    description="speech library (native ARM .so + x86 pure-Python adapter)",
    author="aidenwei",
    include_package_data=True,
    package_data={
        "speech": ["**/*"],
    },
    install_requires=[
        "openai",
        "dashscope",
        "numpy",
        "pyserial",
        "psutil",
    ],
    extras_require={
        "x86": ["sounddevice", "soundfile", "webrtcvad"],
    },
)
