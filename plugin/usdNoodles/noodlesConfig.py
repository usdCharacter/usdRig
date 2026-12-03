#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""
NoodlesConfig - Unified configuration access layer for the usdNoodles editor.

This module provides a singleton configuration manager over the disk-based
settings.

Priority hierarchy (highest to lowest):
1. Disk-based config (~/.usdview/state.json)
2. Hardcoded defaults (in NoodlesSettingsDataModel)

Usage:
    # Initialize during GraphView setup
    from .noodlesConfig import NoodlesConfig
    NoodlesConfig.initialize(settingsObject, graphView=self)

    # Access config values anywhere
    fontSize = NoodlesConfig.get("nodeTitleFontSize", 24.0)
    linkWidth = NoodlesConfig.get("linkLineWidth", 10.0)

    # Save settings
    NoodlesConfig.save()
"""

from pxr import Tf

from .noodlesSettings import NoodlesSettingsDataModel, NoodlesUIState


class NoodlesConfig:
    """
    Singleton configuration manager that handles priority/override logic.
    Provides simple API for accessing settings throughout the editor.

    Priority hierarchy (highest to lowest):
    1. Disk-based config (~/.usdview/state.json)
    2. Hardcoded defaults (in NoodlesSettingsDataModel)
    """

    _instance = None
    _settings = None  # NoodlesSettingsDataModel (from disk/defaults)
    _uiState = None  # NoodlesUIState (UI layout state)

    @classmethod
    def initialize(cls, settingsObject, graphView=None):
        """
        Initialize the config system.
        Called during GraphView initialization.

        Args:
            settingsObject: Settings instance from usdviewq's ConfigManager
            graphView: GraphView instance for UI state tracking (optional)
        """
        if cls._instance is None:
            cls._instance = cls()

        # Create or attach to NoodlesSettingsDataModel
        noodlesSettings = settingsObject.GetChildStateSource("noodles")
        if noodlesSettings is None:
            cls._settings = NoodlesSettingsDataModel(settingsObject)
        else:
            cls._settings = noodlesSettings

        # Create UI state tracker if graphView provided
        if graphView:
            uiState = settingsObject.GetChildStateSource("ui")
            if uiState is None:
                cls._uiState = NoodlesUIState(graphView, settingsObject)
            else:
                cls._uiState = uiState


    @classmethod
    def get(cls, key, default=None):
        """
        Get a configuration value with priority handling.

        Priority: disk settings > provided default

        Args:
            key: Setting key (e.g., "nodeTitleFontSize")
            default: Fallback if not found anywhere

        Returns:
            Configuration value
        """
        # Disk-based settings first
        if cls._settings and hasattr(cls._settings, key):
            return getattr(cls._settings, key)

        # Lowest priority: Provided default
        return default

    @classmethod
    def set(cls, key, value):
        """
        Set a configuration value in the disk-based settings.

        To persist changes, call save() after setting values.

        Args:
            key: Setting key (e.g., "nodeTitleFontSize")
            value: New value for the setting
        """
        if cls._settings and hasattr(cls._settings, key):
            setattr(cls._settings, key, value)
        else:
            Tf.Warn(f"Attempted to set unknown config key: {key}")

    @classmethod
    def settings(cls):
        """
        Get direct access to NoodlesSettingsDataModel for advanced use.

        Returns:
            NoodlesSettingsDataModel instance or None if not initialized
        """
        return cls._settings

    @classmethod
    def uiState(cls):
        """
        Get direct access to NoodlesUIState for UI state management.

        Returns:
            NoodlesUIState instance or None if not initialized
        """
        return cls._uiState

    @classmethod
    def save(cls):
        """
        Save current settings to disk via Settings.save().

        This persists all changes made to disk-based settings to
        ~/.usdview/state.json.
        """
        if cls._settings and cls._settings._parentStateSource:
            cls._settings._parentStateSource.save()

    @classmethod
    def isInitialized(cls):
        """
        Check if the config system has been initialized.

        Returns:
            True if initialized, False otherwise
        """
        return cls._settings is not None
