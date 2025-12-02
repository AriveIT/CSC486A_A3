using System.Collections.Generic;
using UnityEngine;
using UnityEngine.AI;

public class Swarm : MonoBehaviour
{
    public struct BBoid
    {
        public Vector3 position;
        public Vector3 forward;
        public Vector3 velocity;
        public Vector3 alignment;
        public Vector3 cohesion;
        public Vector3 separation;
        public Vector3 obstacle;
        public Vector3 currentTotalForce;

        public BBoid(Vector3 initPos, Vector3 initForward) {
            position = initPos;
            forward = initForward;
            velocity = Vector3.zero;
            alignment = Vector3.zero;
            cohesion = Vector3.zero;
            separation = Vector3.zero;
            obstacle = Vector3.zero;
            currentTotalForce = Vector3.zero;
        }
    }

    public Transform boidPrefab;

    public int numberOfBoids = 200;
    public float boidForceScale = 20f;
    public float maxSpeed = 5.0f;
    public float rotationSpeed = 40.0f;
    public float obstacleCheckRadius = 1.0f;
    public float separationWeight = 1.1f;
    public float alignmentWeight = 0.5f;
    public float cohesionWeight = 1f;
    public float goalWeight = 1f;
    public float obstacleWeight = 0.9f;
    public float wanderWeight = 0.3f;
    public float neighbourDistance = 2.0f;

    public float initializationRadius = 1.0f;
    public float initializationForwardRandomRange = 50f;

    private BBoid[] boids;
    private Transform[] boidObjects;

    private float sqrNeighbourDistance;

    private Vector3 boidZeroGoal;
    private NavMeshPath boidZeroPath;
    private int currentCorner;
    // private bool boidZeroNavigatingTowardGoal = false; // check path status = PathInvalid instead

    private void Start() {
        InitBoids();
        boidZeroPath = new NavMeshPath();
    }

    /// <summary>
    /// Initialize the array of boids
    /// </summary>
    private void InitBoids()
    {
        boids = new BBoid[numberOfBoids];
        boidObjects = new Transform[numberOfBoids];
        sqrNeighbourDistance = neighbourDistance * neighbourDistance;
        for (int i = 0; i < numberOfBoids; i++) {
            
            Vector3 pos;
            // generate positions until one is in radius
            // look at Random.insideUnitSphere
            do {
                pos = new Vector3(
                    transform.position.x + Random.Range(-initializationRadius, initializationRadius),
                    transform.position.y + Random.Range(-initializationRadius, initializationRadius),
                    transform.position.z + Random.Range(-initializationRadius, initializationRadius)
                );
            } while ((pos - transform.position).magnitude > initializationRadius);
            // THIS IS PROBABLY NOT THE RIGHT WAY TO DO THIS
            Vector3 forward = Vector3.Normalize(new Vector3(
                Random.Range(-initializationForwardRandomRange, initializationForwardRandomRange),
                Random.Range(-initializationForwardRandomRange, initializationForwardRandomRange),
                Random.Range(-initializationForwardRandomRange, initializationForwardRandomRange)
            ));

            // Initialize boids struct
            boids[i] = new BBoid(pos, forward);
            boids[i].velocity = forward * maxSpeed;

            boidObjects[i] = Instantiate(boidPrefab, pos, Quaternion.LookRotation(boids[i].forward));
        }
    }

    /// <summary>
    /// Reset the particle forces
    /// </summary>
    private void ResetBoidForces()
    {
        for (int i = 0; i < numberOfBoids; i++) {
            boids[i].alignment = Vector3.zero;
            boids[i].cohesion = Vector3.zero;
            boids[i].separation = Vector3.zero;
            boids[i].obstacle = Vector3.zero;
            boids[i].currentTotalForce = Vector3.zero;
        }
    }

    private bool areNeighbours(int i, int j) {
        if (i == j) return false;

        // if outside neighbour distance or not in vision
        Vector3 displacement = boids[j].position - boids[i].position;

        if (displacement.sqrMagnitude < sqrNeighbourDistance &&
                    Vector3.Dot(displacement, boids[0].forward) > 0f) {
            return true;
        }
        return false;
    }

    private void CalculateBoidForces() {

        for (int i = 0; i < numberOfBoids; i++) {
            int numNeighbours = 0;

            // accumulate neighbour forces
            for (int j = 0; j < numberOfBoids; j++) {
                if (!areNeighbours(i, j))
                    continue;

                // accumulate sums for forces
                boids[i].separation += (boids[i].position - boids[j].position).normalized;
                boids[i].cohesion += boids[j].position;
                boids[i].alignment += boids[j].velocity;
                numNeighbours++;

            }

            // calculate final neighbour forces and total force 
            if (numNeighbours > 0) {
                boids[i].separation = Vector3.Normalize(boids[i].separation / numNeighbours);
                boids[i].cohesion = Vector3.Normalize(boids[i].cohesion / numNeighbours - boids[i].position);
                boids[i].alignment = Vector3.Normalize(boids[i].alignment / numNeighbours - boids[i].velocity);

                // Combine Forces
                boids[i].currentTotalForce += separationWeight * ((boids[i].separation * boidForceScale) - boids[i].velocity);
                boids[i].currentTotalForce += cohesionWeight * ((boids[i].cohesion * boidForceScale) - boids[i].velocity);
                boids[i].currentTotalForce += alignmentWeight * ((boids[i].alignment * boidForceScale) - boids[i].velocity);
            } else {
                boids[i].currentTotalForce += wanderWeight * ((boids[i].velocity * boidForceScale) - boids[i].velocity);
            }

            // Obstacles Force
            Collider[] colliders = Physics.OverlapSphere(boids[i].position, obstacleCheckRadius);
            foreach (Collider c in colliders) {
                Vector3 closestPoint = c.ClosestPointOnBounds(boids[i].position);
                Vector3 difference = boids[i].position - closestPoint;
                Vector3 n = difference.normalized;

                boids[i].obstacle += n / (1f * difference.magnitude); // going from 1f to 2f causes boids to freeze
            }

            // World Bounds Forces
            if (boids[i].position.x > 8f) boids[i].obstacle += new Vector3(8f - boids[i].position.x, 0f, 0f);
            if (boids[i].position.x < -8f) boids[i].obstacle += new Vector3(-8f - boids[i].position.x, 0f, 0f);

            if (boids[i].position.y > 4f) boids[i].obstacle += new Vector3(0f, 4f - boids[i].position.y, 0f);
            if (boids[i].position.y < 1f) boids[i].obstacle += new Vector3(0f, 1f - boids[i].position.y, 0f);

            if (boids[i].position.z > 8f) boids[i].obstacle += new Vector3(0f, 0f, 8f - boids[i].position.z);
            if (boids[i].position.z < -8f) boids[i].obstacle += new Vector3(0f, 0f, -8f - boids[i].position.z);

            boids[i].currentTotalForce += obstacleWeight * ((boids[i].obstacle * boidForceScale) - boids[i].velocity);
        } // for

        // Determine if need to calculate goal force
        if (boidZeroPath.status == NavMeshPathStatus.PathInvalid) 
            return;

        // Get Current Corner
        NavMeshHit hit;
        Vector3 pos;
        if (NavMesh.SamplePosition(boids[0].position, out hit, 4f, NavMesh.AllAreas)) {
            pos = hit.position;
        } else {
            Debug.Log("Error: Sample Position of boidZero not found");
            return;
        }
        
        // if at next corner
        if ((pos - boidZeroPath.corners[currentCorner]).magnitude < 1f) {
            currentCorner++;
        }

        // if at goal
        if (currentCorner == boidZeroPath.corners.Length) {
            boidZeroPath.ClearCorners();
            return;
        }

        // Goal Force
        Vector3 force = boidZeroPath.corners[currentCorner] - pos;
        boids[0].currentTotalForce += goalWeight * (force * boidForceScale - boids[0].velocity);
    }

    private Vector3 GetHeading(BBoid boid) {
        float maxRadsDelta = rotationSpeed * Time.fixedDeltaTime * 0.1f; // 0.1f just to slow things down
        return Vector3.RotateTowards(boid.forward, boid.velocity, maxRadsDelta, 0f);
    }

    private void UpdateBoids() {
        float slowTime = 1f;

        for (int i = 0; i < numberOfBoids; i++) {

            // Symplectic Euler Integration
            boids[i].velocity += Time.fixedDeltaTime * boids[i].currentTotalForce * slowTime;
            boids[i].velocity = Vector3.Normalize(boids[i].velocity) * maxSpeed; // normalize speeds

            boids[i].position += Time.fixedDeltaTime * boids[i].velocity * slowTime;

            boidObjects[i].position = boids[i].position;

            // Needs to be smoothed, otherwise super jittery
            if (boids[i].velocity != Vector3.zero)
                boids[i].forward = GetHeading(boids[i]);
                boidObjects[i].rotation = Quaternion.LookRotation(boids[i].forward);
        }
    }

    /// <summary>
    /// Sim Loop
    /// </summary>
    private void FixedUpdate() {
        ResetBoidForces();
        CalculateBoidForces();
        UpdateBoids();
    }


    private void Update()
    {
        // Render information for boidzero, useful for debugging forces and path planning
        // int boidCount = boids.Length;
        // for (int i = 1; i < boidCount; i++)
        // {
        //     Vector3 boidNeighbourVec = boids[i].position - boids[0].position;
        //     if (areNeighbours(0, i)) { 
        //         Debug.DrawLine(boids[0].position, boids[i].position, Color.blue);
        //     }
        // }
        
        // Debug.DrawLine(boids[0].position, boids[0].position + boids[0].alignment, Color.green);
        // Debug.DrawLine(boids[0].position, boids[0].position + boids[0].separation, Color.magenta);
        // Debug.DrawLine(boids[0].position, boids[0].position + boids[0].cohesion, Color.yellow);
        // Debug.DrawLine(boids[0].position, boids[0].position + boids[0].obstacle, Color.red);
        // Debug.DrawLine(boids[0].position, boids[0].position + boids[0].currentTotalForce, Color.black);

        // if (boidZeroPath.status != NavMeshPathStatus.PathInvalid)
        // {
        //     int cornersLength = boidZeroPath.corners.Length;
        //     for (int i = 0; i < cornersLength - 1; i++)
        //         Debug.DrawLine(boidZeroPath.corners[i], boidZeroPath.corners[i + 1], Color.black);
        // }
        
    }

    public void SetGoal(Vector3 goal)
    {
        // Do not make new path is boidZero is currently following path
        if (boidZeroPath.status != NavMeshPathStatus.PathInvalid) {
            return;
        }
        boidZeroGoal = goal;
        currentCorner = 0;

        NavMeshHit hit;
        Vector3 start; 
        if (NavMesh.SamplePosition(boids[0].position, out hit, 4f, NavMesh.AllAreas)) {
            start = hit.position;
        } else {
            Debug.Log("Error: Sample Position of boidZero not found");
            return;
        }

        NavMesh.CalculatePath(start, boidZeroGoal, NavMesh.AllAreas, boidZeroPath);
    }
}

