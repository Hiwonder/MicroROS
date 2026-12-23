#!/bin/bash
sudo cp *.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable find_device.service remote.service
sudo systemctl start find_device.service remote.service

