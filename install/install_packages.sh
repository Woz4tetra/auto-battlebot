#!/bin/bash

install_packages() {
    local packages_file="${1:-packages.txt}"
    
    if [ ! -f "$packages_file" ]; then
        echo "Error: $packages_file not found"
        exit 1
    fi

    local packages
    packages=$(grep -v '^#' "$packages_file" | grep -v '^$')

    if [ -z "$packages" ]; then
        echo "No packages specified in $packages_file"
        return
    fi

    echo "Checking required packages..."
    local missing_packages=""
    local pkg

    while IFS= read -r pkg; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            missing_packages="$missing_packages $pkg"
        fi
    done <<< "$packages"

    if [ -n "$missing_packages" ]; then
        echo "Installing missing packages:$missing_packages"
        sudo apt update
        sudo apt install -y $missing_packages
    else
        echo "All required packages already installed"
    fi
}
