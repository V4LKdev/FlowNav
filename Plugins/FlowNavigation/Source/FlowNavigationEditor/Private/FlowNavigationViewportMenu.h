#pragma once

#include "FlowNavigationDebug.h"

class AFlowNavigationGoal;

namespace UE::FlowNavigation
{
bool CanPreviewGoal(const AFlowNavigationGoal* Goal);
bool IsGoalPreviewVisible(const AFlowNavigationGoal* Goal, EFlowNavigationDebugMode Mode);
void ToggleGoalPreview(AFlowNavigationGoal* Goal, EFlowNavigationDebugMode Mode);
void RegisterViewportMenu();
void UnregisterViewportMenu();
}
