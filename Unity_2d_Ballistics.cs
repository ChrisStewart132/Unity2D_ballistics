using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Static utility for estimating 2D ballistic trajectories, mirroring Unity's discrete physics.
/// </summary>
public static class Unity_2d_Ballistics
{
    // Renamed to avoid collision with struct of the same name.
    // This enum seems to indicate what *type* of state might be requested,
    // but the current `CalculateObjectState` returns a Vector2 (position).
    // It's kept for potential future expansion or clarification.
    public enum PhysicsSimulationStage
    {
        Position,
        Velocity,
        Acceleration
    }

    /// <summary>
    /// Represents the initial state of an object for trajectory calculation.
    /// </summary>
    public struct ObjectState
    {
        public Vector2 Position;     // Initial position
        public Vector2 Velocity;     // Initial velocity
        public float UnityGravity;   // Gravity scale (e.g., 1.0 for normal gravity)
        public float UnityDrag;      // Linear drag coefficient
        // Acceleration is typically derived from UnityGravity and Physics2D.gravity
    }

    /// <summary>
    /// Calculates the position of an object at a given time 't' based on its initial state,
    /// considering gravity and linear drag, mirroring Unity's Box2D physics.
    /// </summary>
    /// <param name="currentState">The initial state (position, velocity, gravity scale, drag).</param>
    /// <param name="t">The time (in seconds) at which to calculate the object's position.</param>
    /// <returns>The estimated Vector2 position at time 't'.</returns>
    public static Vector2 CalculateObjectState(ObjectState currentState, float t)
    {
        float gravityAcc = Physics2D.gravity.y * currentState.UnityGravity;

        // Calculate displacement for X and Y components separately
        float offsetX = Box2D_Displacement(currentState.Velocity.x, currentState.UnityDrag, t, 0f);
        float offsetY = Box2D_Displacement(currentState.Velocity.y, currentState.UnityDrag, t, gravityAcc);

        return currentState.Position + new Vector2(offsetX, offsetY);
    }

    /// <summary>
    /// Creates a new ObjectState by applying a firing angle and speed to a base state.
    /// </summary>
    /// <param name="baseState">The starting state (Position, Gravity, Drag must be set).</param>
    /// <param name="angleDegrees">The firing angle in degrees.</param>
    /// <param name="initialSpeed">The magnitude of the velocity.</param>
    public static ObjectState SetTrajectoryVelocity(ObjectState baseState, float angleDegrees, float initialSpeed)
    {
        float angleRad = angleDegrees * Mathf.Deg2Rad;
        
        // Calculate velocity vector using Trig
        baseState.Velocity = new Vector2(Mathf.Cos(angleRad), Mathf.Sin(angleRad)) * initialSpeed;
        
        return baseState;
    }
    // Usage Example:
    // ObjectState myState = Unity_2d_Ballistics.SetTrajectoryVelocity(baseState, 45f, 20f);
    // Vector2 posAtT = Unity_2d_Ballistics.CalculateObjectState(myState, 1.5f);

    #region Ballistic Interception Solver
    public static bool SolveBallisticToBallistic(
        ObjectState targetState, 
        ObjectState interceptorBase, 
        float interceptorSpeed, 
        float acceptableError,
        out float interceptTime, 
        out float firingAngle)
    {
        // 1. Initial Guess (Linear)
        float t = CalculateLinearInterceptTime(
            interceptorBase.Position, 
            interceptorSpeed, 
            targetState.Position, 
            targetState.Velocity
        );

        // Best-effort tracking
        float minError = float.MaxValue;
        float bestT = t;
        float bestAngle = 0f;

        int maxIterations = 32;
        float gravY = Physics2D.gravity.y * interceptorBase.UnityGravity;

        for (int i = 0; i < maxIterations; i++)
        {
            // A. Where is target?
            Vector2 targetPos = CalculateObjectState(targetState, t);
            
            // B. Where is our gravity center?
            float dropY = Box2D_Displacement(0, interceptorBase.UnityDrag, t, gravY);
            Vector2 currentCenter = CalculateObjectState(interceptorBase, t);

            // C. How far can we reach?
            float reachableRadius = Box2D_Displacement(interceptorSpeed, interceptorBase.UnityDrag, t, 0);

            // D. Calculate error
            float distToTarget = Vector2.Distance(currentCenter, targetPos);
            float error = distToTarget - reachableRadius;

            // E. Update Best-Effort Cache
            // We use absolute error because we want the moment the circle is closest to target
            if (Mathf.Abs(error) < minError)
            {
                minError = Mathf.Abs(error);
                bestT = t;
                Vector2 aimDir = targetPos - currentCenter;
                bestAngle = Mathf.Atan2(aimDir.y, aimDir.x) * Mathf.Rad2Deg;
            }

            // F. Success Check
            if (minError < acceptableError)
            {
                interceptTime = bestT;
                firingAngle = bestAngle;
                return true; 
            }

            // G. Adaptive Nudge (The Newton-Secant Step)
            // We want to know how fast the 'gap' is closing.
            // Gap closing speed = (Our Bullet Speed) - (Target's speed relative to us)

            Vector2 targetVel = targetState.Velocity; 
            Vector2 towardTarget = (targetPos - interceptorBase.Position).normalized;

            // How much of the target's velocity is moving AWAY from us?
            float targetEscapeSpeed = Vector2.Dot(targetVel, towardTarget);

            // Relative Closing Speed
            float closingSpeed = interceptorSpeed - targetEscapeSpeed;

            // If closingSpeed is positive, we are gaining on it.
            // If closingSpeed is negative, the target is faster than the bullet!
            float tDelta = error / Mathf.Max(closingSpeed, 1f);

            t += tDelta;

            // Bounds check: don't look into the past or too far into the future
            if (t <= 0 || t > 30f) break; 
        }

        // If we are here, we didn't find a "perfect" hit.
        // Return the closest thing we found.
        interceptTime = bestT;
        firingAngle = bestAngle;
        
        // Return true if the best error was "reasonably close", 
        // or false if it's a total miss.
        return minError < acceptableError;
    }

  
    #endregion

    #region Physics utility methods
    
    /// <summary>
    /// Standard Linear Intercept logic: Solve quadratic for (Vtarget^2 - S^2)t^2 + 2(P*V)t + P^2 = 0
    /// </summary>
    private static float CalculateLinearInterceptTime(Vector2 shooterPos, float bulletSpeed, Vector2 targetPos, Vector2 targetVel)
    {
        Vector2 relativePos = targetPos - shooterPos;
        float a = Vector2.Dot(targetVel, targetVel) - (bulletSpeed * bulletSpeed);
        float b = 2f * Vector2.Dot(targetVel, relativePos);
        float c = Vector2.Dot(relativePos, relativePos);

        float determinant = b * b - 4f * a * c;

        if (determinant < 0) return 2.0f; // Default guess if impossible

        float t1 = (-b + Mathf.Sqrt(determinant)) / (2f * a);
        float t2 = (-b - Mathf.Sqrt(determinant)) / (2f * a);

        if (t1 > 0 && t2 > 0) return Mathf.Min(t1, t2);
        if (t1 > 0) return t1;
        if (t2 > 0) return t2;
        return 2.0f; 
    }

    #endregion


    #region Box2d utility methods (mirroring Unity's discrete physics)

    // Helper method to get the fixed delta time, consistent with Unity's physics steps.
    private static float GetDT() => Time.fixedDeltaTime > 0f ? Time.fixedDeltaTime : 0.02f;

    // Helper method to calculate exact Box2D discrete displacement over time.
    private static float Box2D_Displacement(float initialSpeed, float drag, float time, float acceleration = 0f)
    {
        float dt = GetDT();
        float n = time / dt; 
        float d = drag * dt;
        float D = 1f / (1f + d);
        float A = acceleration * dt;

        // Perfectly Accurate to Unity (Discrete Box2D):
        if (drag <= 0.001f) return (initialSpeed * time) + (0.5f * acceleration * time * (time + dt));

        float D_n = Mathf.Pow(D, n);
        float oneMinusD = Mathf.Max(1f - D, 0.000001f);
        
        float term1 = initialSpeed * D * (1f - D_n) / oneMinusD;
        float C = (A * D) / oneMinusD;
        float term2 = C * (n - D * (1f - D_n) / oneMinusD);

        return (term1 + term2) * dt;
    }

    #endregion
}
